//! Regression witnesses for arithmetic, projections and root counts over a selected real root.

mod projection_budget;

use super::*;
use crate::algebraic::{
    AlgebraicRootValidationReport, AlgebraicRootValidationStatus,
    algebraic_root_payload_replays_strictly, validate_algebraic_root_representation,
};
use crate::root_isolation::IsolatedRootInterval;
use crate::symbolic::SymbolId;

/// Embed a signed integer exactly for a coefficient or interval bound.
fn real(value: i64) -> Real {
    Real::from(value)
}

/// Form an exact ratio of signed integers. A zero fixture denominator panics.
fn rational(numerator: i64, denominator: i64) -> Real {
    (real(numerator) / real(denominator)).unwrap()
}

/// Build a fixture with a claimed count of one and no point witness. Check local payload
/// validity under the supplied policy. The fixture author supplies the isolating interval.
pub(super) fn represented_root(
    polynomial_coefficients: Vec<Real>,
    lower: Real,
    upper: Real,
    policy: PredicatePolicy,
) -> AlgebraicRootRepresentation {
    let mut root = AlgebraicRootRepresentation {
        constraint_index: 0,
        symbol: SymbolId(0),
        interval_index: 0,
        polynomial_coefficients,
        interval: IsolatedRootInterval {
            lower,
            upper,
            exact_root: None,
            distinct_root_count: 1,
        },
        validation: AlgebraicRootValidationReport {
            status: AlgebraicRootValidationStatus::Valid,
            message: None,
        },
    };
    root.validation = validate_algebraic_root_representation(&root, policy);
    assert!(root.is_valid());
    root
}

/// Select a scalar by its monic linear polynomial, singleton interval and explicit point witness.
/// Fail the fixture if that representation does not validate.
fn represented_exact_root(value: Real, policy: PredicatePolicy) -> AlgebraicRootRepresentation {
    let mut root = AlgebraicRootRepresentation {
        constraint_index: 0,
        symbol: SymbolId(0),
        interval_index: 0,
        polynomial_coefficients: vec![-value.clone(), Real::one()],
        interval: IsolatedRootInterval {
            lower: value.clone(),
            upper: value.clone(),
            exact_root: Some(value),
            distinct_root_count: 1,
        },
        validation: AlgebraicRootValidationReport {
            status: AlgebraicRootValidationStatus::Valid,
            message: None,
        },
    };
    root.validation = validate_algebraic_root_representation(&root, policy);
    assert!(root.is_valid());
    root
}

/// Compare the unique real root of a cubic with the positive root of a sextic for the same cube
/// root of two. Check equality and both strict signs on the selected sheet.
#[test]
fn two_selected_roots_prove_a_zero_on_the_single_real_sheet() {
    // beta is the only real root of y^3 - 2; x0 = 2^(1/3) is the only
    // root of x^6 - 4 in [1, 2]. The predicate x - y vanishes at
    // (beta, x0) while each Bernstein bracket of x0 stays unseparated.
    let beta = represented_root(
        vec![real(-2), real(0), real(0), real(1)],
        real(1),
        real(2),
        PredicatePolicy::STRICT,
    );
    let x0 = represented_root(
        vec![
            real(-4),
            real(0),
            real(0),
            real(0),
            real(0),
            real(0),
            real(1),
        ],
        real(1),
        real(2),
        PredicatePolicy::STRICT,
    );
    let sources = [beta, x0];
    let tensor = |terms: &[((usize, usize), i64)]| {
        let layout = crate::tensor_resultant::DenseTensorPolynomial::zero(vec![2, 2]).unwrap();
        let mut coefficients = vec![Real::zero(); 4];
        for ((first, second), value) in terms {
            coefficients[layout.storage_index(&[*first, *second]).unwrap()] = real(*value);
        }
        crate::tensor_resultant::DenseTensorPolynomial::try_new(vec![2, 2], coefficients).unwrap()
    };
    let check = |polynomial: crate::tensor_resultant::DenseTensorPolynomial| {
        dense_sign_at_two_selected_roots(&polynomial, &sources).unwrap()
    };
    assert_eq!(
        check(tensor(&[((0, 1), 1), ((1, 0), -1)])),
        Some(Ordering::Equal)
    );
    assert_eq!(
        check(tensor(&[((0, 1), 2), ((1, 0), -2), ((0, 0), 1)])),
        Some(Ordering::Greater)
    );
    assert_eq!(
        check(tensor(&[((0, 1), -1), ((1, 0), -1)])),
        Some(Ordering::Less)
    );
}

/// Check exact signs at the positive square roots of two and three, including their
/// product-square relation and expressions of opposite signs.
#[test]
fn two_selected_roots_sign_zero_and_nonzero_values_exactly() {
    let sqrt_two = represented_root(
        vec![real(-2), real(0), real(1)],
        real(1),
        real(2),
        PredicatePolicy::STRICT,
    );
    let sqrt_three = represented_root(
        vec![real(-3), real(0), real(1)],
        real(1),
        real(2),
        PredicatePolicy::STRICT,
    );
    let sources = [sqrt_two, sqrt_three];
    // Dense layout: dimensions [3, 3], axis 0 is sqrt(2), axis 1 sqrt(3).
    let tensor = |terms: &[((usize, usize), i64)]| {
        let layout = crate::tensor_resultant::DenseTensorPolynomial::zero(vec![3, 3]).unwrap();
        let mut coefficients = vec![Real::zero(); 9];
        for ((first, second), value) in terms {
            coefficients[layout.storage_index(&[*first, *second]).unwrap()] = real(*value);
        }
        crate::tensor_resultant::DenseTensorPolynomial::try_new(vec![3, 3], coefficients).unwrap()
    };
    let check = |polynomial: crate::tensor_resultant::DenseTensorPolynomial| {
        dense_sign_at_two_selected_roots(&polynomial, &sources).unwrap()
    };
    // (sqrt2 * sqrt3)^2 - 6 = 0.
    assert_eq!(
        check(tensor(&[((2, 2), 1), ((0, 0), -6)])),
        Some(Ordering::Equal)
    );
    // sqrt2 * sqrt3 - 2 > 0, and its negation is negative.
    assert_eq!(
        check(tensor(&[((1, 1), 1), ((0, 0), -2)])),
        Some(Ordering::Greater)
    );
    assert_eq!(
        check(tensor(&[((1, 1), -1), ((0, 0), 2)])),
        Some(Ordering::Less)
    );
    // sqrt2 - sqrt3 < 0 and sqrt2 + sqrt3 - 3 > 0.
    assert_eq!(
        check(tensor(&[((1, 0), 1), ((0, 1), -1)])),
        Some(Ordering::Less)
    );
    assert_eq!(
        check(tensor(&[((1, 0), 1), ((0, 1), 1), ((0, 0), -3)])),
        Some(Ordering::Greater)
    );
}

/// Carry a cube root of π/4 through fresh arithmetic batches and check reduced degree, root
/// replay, cache lifetime and shared storage on clone.
#[test]
fn owned_field_values_keep_exact_coefficients_reduced_across_batches() {
    let root = represented_root(
        vec![-Real::pi(), real(0), real(0), real(4)],
        real(0),
        real(1),
        PredicatePolicy::STRICT,
    );
    let mut field = AlgebraicField::new(&root).unwrap();
    let alpha = field
        .rational_function(&root, vec![real(0), real(1)], vec![real(1)])
        .unwrap();
    let cube = field.pow(&alpha, 3).unwrap();
    let expected = field.constant((Real::pi() / real(4)).unwrap()).unwrap();
    assert_eq!(
        field
            .sign(&field.subtract(&cube, &expected).unwrap())
            .unwrap(),
        Ordering::Equal
    );
    assert_eq!(field.sign(&alpha).unwrap(), Ordering::Greater);
    let separated = field
        .subtract(&alpha, &field.constant(rational(9, 10)).unwrap())
        .unwrap();
    assert_eq!(field.sign(&separated).unwrap(), Ordering::Greater);
    let mut retained = field.finish(alpha).unwrap();
    assert_ne!(retained.selected_root().interval, root.interval);
    for _ in 0..32 {
        let mut batch = AlgebraicField::from_value(&retained).unwrap();
        assert!(batch.state.signed_polynomials.is_empty());
        assert!(batch.state.inverse_polynomials.is_empty());
        assert!(batch.transports.borrow().is_empty());
        // alpha -> alpha^4/(pi/4) = alpha, without a growing expression tree.
        let fourth = batch.pow(&retained, 4).unwrap();
        let factor = batch.constant((Real::pi() / real(4)).unwrap()).unwrap();
        let next = batch.divide(&fourth, &factor).unwrap();
        assert_eq!(
            batch
                .sign(&batch.subtract(&next, &retained).unwrap())
                .unwrap(),
            Ordering::Equal
        );
        retained = batch.finish(next).unwrap();
        let (numerator, denominator) = retained.coefficients();
        assert!(numerator.len() < root.polynomial_coefficients.len());
        assert!(denominator.is_none_or(|d| d.len() < root.polynomial_coefficients.len()));
        assert!(algebraic_root_payload_replays_strictly(
            retained.selected_root()
        ));
    }
    let clone = retained.clone();
    assert!(Arc::ptr_eq(&clone.element, &retained.element));
    assert!(Arc::ptr_eq(&clone.root, &retained.root));
}

/// Compare independent presentations of the same root and transport its opposite conjugate, whose
/// product with the original root must reduce to −2.
#[test]
fn owned_field_values_preserve_identity_and_transport_distinct_conjugates() {
    let root = represented_root(
        vec![real(-2), real(0), real(1)],
        real(1),
        real(2),
        PredicatePolicy::STRICT,
    );
    let same = represented_root(
        vec![real(-4), real(0), real(2)],
        rational(7, 5),
        rational(3, 2),
        PredicatePolicy::STRICT,
    );
    let conjugate = represented_root(
        root.polynomial_coefficients.clone(),
        real(-2),
        real(-1),
        PredicatePolicy::STRICT,
    );
    let mut first = AlgebraicField::new(&root).unwrap();
    let original = first
        .rational_function(&root, vec![real(0), real(1)], vec![real(1)])
        .unwrap();
    let mut other = AlgebraicField::new(&same).unwrap();
    let equivalent = other
        .rational_function(&same, vec![real(0), real(1)], vec![real(1)])
        .unwrap();
    assert_eq!(
        first
            .sign(&first.subtract(&original, &equivalent).unwrap())
            .unwrap(),
        Ordering::Equal
    );
    assert!(
        first
            .rational_function(&same, vec![real(0), real(1)], vec![real(1)])
            .is_ok()
    );
    let transported = first
        .rational_function(&conjugate, vec![real(0), real(1)], vec![real(1)])
        .unwrap();
    assert_eq!(first.sign(&transported).unwrap(), Ordering::Less);
    assert_eq!(
        first
            .sign(&first.add(&original, &transported).unwrap())
            .unwrap(),
        Ordering::Equal
    );
    let mut foreign = AlgebraicField::new(&conjugate).unwrap();
    let negative = foreign
        .rational_function(&conjugate, vec![real(0), real(1)], vec![real(1)])
        .unwrap();
    let product = first.multiply(&original, &negative).unwrap();
    assert_eq!(product.exact_value(), Some(&real(-2)));
    let independent = foreign.constant(Real::pi()).unwrap();
    assert_eq!(
        first
            .sign(&first.add(&original, &independent).unwrap())
            .unwrap(),
        Ordering::Greater
    );
    assert_eq!(
        first.finish(independent).unwrap().exact_value(),
        Some(&Real::pi())
    );
}

/// Invert a denominator vanishing only at a foreign root, reject division at the selected pole,
/// and reuse the finite inverse in a fresh batch.
#[test]
fn owned_field_values_reject_poles_and_preserve_local_denominator_domains() {
    // The carrier also owns 3, but the selected root is sqrt(2).
    let root = represented_root(
        vec![real(6), real(-2), real(-3), real(1)],
        real(1),
        real(2),
        PredicatePolicy::STRICT,
    );
    let mut field = AlgebraicField::new(&root).unwrap();
    let old = field
        .rational_function(&root, vec![real(0), real(1)], vec![real(1)])
        .unwrap();
    for numerator in [vec![real(0)], vec![real(1)]] {
        assert_eq!(
            field
                .rational_function(&root, numerator, vec![real(-2), real(0), real(1)])
                .unwrap_err(),
            AlgebraicFieldError::DivisionByZero
        );
    }
    let inverse = field
        .rational_function(&root, vec![real(1)], vec![real(-3), real(1)])
        .unwrap();
    assert_eq!(field.selected_root().polynomial_coefficients.len(), 3);
    assert_eq!(field.sign(&inverse).unwrap(), Ordering::Less);
    let denominator = field
        .subtract(&old, &field.constant(real(3)).unwrap())
        .unwrap();
    let product = field.multiply(&inverse, &denominator).unwrap();
    assert_eq!(
        field
            .sign(
                &field
                    .subtract(&product, &field.constant(real(1)).unwrap())
                    .unwrap()
            )
            .unwrap(),
        Ordering::Equal
    );
    let retained = field.finish(inverse).unwrap();
    assert_eq!(retained.selected_root().polynomial_coefficients.len(), 3);
    let mut next = AlgebraicField::from_value(&retained).unwrap();
    assert_eq!(
        next.sign(&next.multiply(&retained, &denominator).unwrap())
            .unwrap(),
        Ordering::Greater
    );
    assert_eq!(
        next.divide(&retained, &next.constant(real(0)).unwrap())
            .unwrap_err(),
        AlgebraicFieldError::DivisionByZero
    );
}

/// Import a scaled cube root twice. Check the cached affine relation, the transported inverse and
/// the coefficients retained for the next batch.
#[test]
fn owned_field_transport_reuses_affine_evidence_and_preserves_poles() {
    let alpha = represented_root(
        vec![-Real::pi(), real(0), real(0), real(4)],
        real(0),
        real(1),
        PredicatePolicy::STRICT,
    );
    let beta = represented_root(
        vec![-Real::pi(), real(0), real(0), real(32)],
        real(0),
        rational(1, 2),
        PredicatePolicy::STRICT,
    );
    let mut field = AlgebraicField::new(&alpha).unwrap();
    let expected = field
        .rational_function(&alpha, vec![real(0), rational(1, 2)], vec![real(1)])
        .unwrap();
    let mut foreign = AlgebraicField::new(&beta).unwrap();
    let value = foreign
        .rational_function(&beta, vec![real(0), real(1)], vec![real(1)])
        .unwrap();
    for _ in 0..32 {
        assert_eq!(
            field
                .sign(&field.subtract(&value, &expected).unwrap())
                .unwrap(),
            Ordering::Equal
        );
        let direct = field
            .rational_function(&beta, vec![real(0), real(1)], vec![real(1)])
            .unwrap();
        assert_eq!(
            field
                .sign(&field.subtract(&direct, &expected).unwrap())
                .unwrap(),
            Ordering::Equal
        );
        assert_eq!(field.transports.borrow().len(), 1);
    }
    for numerator in [vec![real(0)], vec![real(1)]] {
        assert_eq!(
            field
                .rational_function(&beta, numerator, beta.polynomial_coefficients.clone())
                .unwrap_err(),
            AlgebraicFieldError::DivisionByZero
        );
    }
    let inverse = foreign
        .rational_function(&beta, vec![real(-1)], vec![real(0), real(1)])
        .unwrap();
    let product = field.multiply(&inverse, &expected).unwrap();
    assert_eq!(
        field
            .sign(
                &field
                    .add(&product, &field.constant(real(1)).unwrap())
                    .unwrap()
            )
            .unwrap(),
        Ordering::Equal
    );
    let cube = field.pow(&value, 3).unwrap();
    assert_eq!(cube.exact_value(), Some(&(Real::pi() / real(32)).unwrap()));
    let retained = field.finish(value).unwrap();
    assert_eq!(retained.coefficients().0, &[real(0), rational(1, 2)]);
    let mut next = AlgebraicField::from_value(&retained).unwrap();
    assert!(next.transports.borrow().is_empty());
    assert_eq!(next.sign(&retained).unwrap(), Ordering::Greater);
}

/// Transport the affine image of √2 with scale √3 and translation π and compare it to the same
/// expression in the original field.
#[test]
fn owned_field_transport_accepts_exact_real_affine_coefficients() {
    let alpha = represented_root(
        vec![real(-2), real(0), real(1)],
        real(1),
        real(2),
        PredicatePolicy::STRICT,
    );
    let scale = real(3).sqrt().unwrap();
    let beta = crate::algebraic::transform_algebraic_root_affine(
        &alpha,
        scale.clone(),
        Real::pi(),
        PredicatePolicy::STRICT,
    )
    .representation
    .unwrap();
    let mut field = AlgebraicField::new(&alpha).unwrap();
    let expected = field
        .rational_function(&alpha, vec![Real::pi(), scale], vec![real(1)])
        .unwrap();
    let actual = field
        .rational_function(&beta, vec![real(0), real(1)], vec![real(1)])
        .unwrap();
    assert_eq!(
        field
            .sign(&field.subtract(&actual, &expected).unwrap())
            .unwrap(),
        Ordering::Equal
    );
    assert!(actual.coefficients().0.len() < alpha.polynomial_coefficients.len());
}

/// Import a finished value into fields that need its refined quadratic or its original cubic
/// presentation. Check equality to the destination expression and reuse the recorded transports.
#[test]
fn owned_field_transport_reuses_refined_and_original_presentations() {
    let beta = represented_root(
        vec![real(6), real(-2), real(-3), real(1)],
        real(1),
        real(2),
        PredicatePolicy::STRICT,
    );
    let mut foreign = AlgebraicField::new(&beta).unwrap();
    let value = foreign
        .rational_function(&beta, vec![real(0), real(1)], vec![real(1)])
        .unwrap();
    // A finite inverse removes the factor belonging to the foreign root 3.
    foreign
        .rational_function(&beta, vec![real(1)], vec![real(-3), real(1)])
        .unwrap();
    let retained = foreign.finish(value).unwrap();
    assert_eq!(retained.selected_root().polynomial_coefficients.len(), 3);
    for (coefficients, lower, upper, scale, transports) in [
        (
            vec![real(-3), real(0), real(1)],
            real(1),
            real(2),
            rational(2, 3).sqrt().unwrap(),
            2,
        ),
        (
            vec![real(6), real(-4), real(-12), real(8)],
            rational(1, 2),
            real(1),
            real(2),
            1,
        ),
    ] {
        let alpha = represented_root(coefficients, lower, upper, PredicatePolicy::STRICT);
        let mut field = AlgebraicField::new(&alpha).unwrap();
        let expected = field
            .rational_function(&alpha, vec![real(0), scale], vec![real(1)])
            .unwrap();
        // The first context needs the retained quadratic factor; the
        // second needs the original cubic presentation. Neither is lost.
        for _ in 0..32 {
            assert_eq!(
                field
                    .sign(&field.subtract(&retained, &expected).unwrap())
                    .unwrap(),
                Ordering::Equal
            );
            let imported = field
                .rational_function(&beta, vec![real(0), real(1)], vec![real(1)])
                .unwrap();
            assert_eq!(
                field
                    .sign(&field.subtract(&imported, &expected).unwrap())
                    .unwrap(),
                Ordering::Equal
            );
            assert_eq!(field.transports.borrow().len(), transports);
        }
    }
}

/// Select two positive roots of one quartic. An unproved embedding must return an undecided error
/// and leave the transport cache empty.
#[test]
fn owned_field_does_not_invent_an_unproved_parameter_embedding() {
    let alpha = represented_root(
        vec![real(9), real(0), real(-40), real(0), real(16)],
        real(0),
        real(1),
        PredicatePolicy::STRICT,
    );
    let beta = represented_root(
        alpha.polynomial_coefficients.clone(),
        real(1),
        real(2),
        PredicatePolicy::STRICT,
    );
    let mut field = AlgebraicField::new(&alpha).unwrap();
    assert_eq!(
        field
            .rational_function(&beta, vec![real(0), real(1)], vec![real(1)])
            .unwrap_err(),
        AlgebraicFieldError::Undecided
    );
    assert!(field.transports.borrow().is_empty());
}

/// Finish a squared parameter created before removing a foreign cubic factor. It reduces to 2 in
/// the selected quadratic field while the old shared presentation remains available.
#[test]
fn owned_field_finishing_reduces_older_values_after_factor_removal() {
    let root = represented_root(
        vec![real(6), real(-2), real(-3), real(1)],
        real(1),
        real(2),
        PredicatePolicy::STRICT,
    );
    let mut field = AlgebraicField::new(&root).unwrap();
    let old = field
        .rational_function(&root, vec![real(0), real(0), real(1)], vec![real(1)])
        .unwrap();
    assert_eq!(old.coefficients().0.len(), 3);
    let _inverse = field
        .rational_function(&root, vec![real(1)], vec![real(-3), real(1)])
        .unwrap();
    assert_eq!(field.selected_root().polynomial_coefficients.len(), 3);
    let retained = field.finish(old.clone()).unwrap();
    assert_eq!(retained.exact_value(), Some(&real(2)));
    assert_eq!(retained.selected_root().polynomial_coefficients.len(), 3);
    assert_eq!(old.coefficients().0.len(), 3); // A shared older value is unchanged.
    assert_eq!(old.selected_root().polynomial_coefficients.len(), 4);
    let next = AlgebraicField::from_value(&retained).unwrap();
    let sum = next.add(&old, &next.constant(real(1)).unwrap()).unwrap();
    assert_eq!(sum.exact_value(), Some(&real(3)));
}

/// Modify the defining polynomial of a validated singleton. Field construction and import must
/// both reject its stale validation.
#[test]
fn owned_field_admission_replays_stale_root_payloads() {
    let mut root = represented_exact_root(Real::pi(), PredicatePolicy::STRICT);
    root.polynomial_coefficients[0] = -Real::pi() - real(1);
    assert!(root.is_valid()); // The cached flag alone is not an admission proof.
    assert_eq!(
        AlgebraicField::new(&root).unwrap_err(),
        AlgebraicFieldError::InvalidEvidence
    );
    let valid = represented_exact_root(real(2), PredicatePolicy::STRICT);
    let mut field = AlgebraicField::new(&valid).unwrap();
    assert_eq!(
        field
            .rational_function(&root, vec![real(0), real(1)], vec![real(1)])
            .unwrap_err(),
        AlgebraicFieldError::InvalidEvidence
    );
}

/// Deflate a triple diagonal root in a quartic fiber and check the multiplicity and surviving
/// linear factor.
#[test]
fn diagonal_fiber_deflation_removes_the_exact_local_multiplicity() {
    // F(x, y) = (y - x)^3 (y + 1). At every selected x = alpha the
    // correlated root y = alpha has multiplicity three and leaves y + 1.
    let polynomial = BivariatePolynomial::new(vec![
        vec![real(0), real(0), real(0), real(1), real(1)],
        vec![real(0), real(0), real(-3), real(-3)],
        vec![real(0), real(3), real(3)],
        vec![real(-1), real(-1)],
    ]);
    let expected = BivariatePolynomial::new(vec![vec![real(1), real(1)]]);
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        let alpha = represented_root(
            vec![real(-1), real(0), real(2)],
            rational(2, 3),
            rational(3, 4),
            policy,
        );
        let report = deflate_bivariate_fiber_diagonal_root_at_algebraic_parameter(
            &polynomial,
            CurveResultantParameter::First,
            &alpha,
            policy,
        );
        assert_eq!(
            report.status,
            AlgebraicFiberDiagonalDeflationStatus::Deflated
        );
        assert_eq!(report.multiplicity, 3);
        assert_eq!(report.reduced_polynomial, Some(expected.clone()));
        assert_eq!(report.certainty, Certainty::Exact);
    }
}

/// Export unequal coefficient rows in both axis orders. Check zero padding on transposition and
/// refusal of an explicit field denominator.
#[test]
fn local_fiber_export_moves_ragged_coefficients_in_both_orientations() {
    let fiber = vec![
        LocalFieldElement {
            numerator: vec![real(1), real(2)],
            denominator: None,
        },
        LocalFieldElement {
            numerator: vec![real(3)],
            denominator: None,
        },
    ];
    assert_eq!(
        local_fiber_to_bivariate(fiber.clone(), CurveResultantParameter::First).unwrap(),
        Some(BivariatePolynomial::new(vec![
            vec![real(1), real(3)],
            vec![real(2), Real::zero()],
        ]))
    );
    assert_eq!(
        local_fiber_to_bivariate(fiber, CurveResultantParameter::Second).unwrap(),
        Some(BivariatePolynomial::new(vec![
            vec![real(1), real(2)],
            vec![real(3)],
        ]))
    );

    assert_eq!(
        local_fiber_to_bivariate(
            vec![LocalFieldElement {
                numerator: vec![real(1)],
                denominator: Some(vec![Real::one()]),
            }],
            CurveResultantParameter::First,
        )
        .unwrap(),
        None
    );
}

/// Sign constants using native scalar evidence while preserving the existing parameter-dependent
/// cache entry and the refinement count.
#[test]
fn local_constant_signs_reuse_native_proofs_without_field_cache_entries() {
    let tiny = real(2).powi_i64(-3000).unwrap();
    let atom = (real(2).sqrt().unwrap() + Real::one()).sin();
    let upper = &atom + real(2);
    let lower = &atom - Real::one();
    let retained =
        Real::diff_of_products(&Real::one(), &upper, &Real::one(), &lower) - real(3) + &tiny;
    assert!(retained.immediate_sign().is_none());
    assert_eq!(retained.exact_rational_normal_form(), tiny.exact_rational());
    assert!(retained.exact_rational_ref().is_none());
    assert_eq!(
        retained.immediate_sign(),
        Some(hyperreal::RealSign::Positive)
    );
    let constants = [
        (real(-2), Ordering::Less),
        (Real::zero(), Ordering::Equal),
        (real(2), Ordering::Greater),
        (-tiny.clone(), Ordering::Less),
        (tiny, Ordering::Greater),
        (-real(2).sqrt().unwrap(), Ordering::Less),
        (real(2).sqrt().unwrap(), Ordering::Greater),
        (-Real::pi(), Ordering::Less),
        (Real::pi(), Ordering::Greater),
        (-retained.clone(), Ordering::Less),
        (retained, Ordering::Greater),
    ];
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        let alpha = represented_root(
            vec![real(-2), Real::zero(), Real::one()],
            Real::one(),
            real(2),
            policy,
        );
        let mut field = LocalAlgebraicField::new(&alpha, policy).unwrap();
        let dependent = vec![Real::one(), Real::one()];
        assert_eq!(field.sign_polynomial(&dependent), Ok(Ordering::Greater));
        assert_eq!(field.signed_polynomials.len(), 1);
        for (constant, expected) in &constants {
            let polynomial = std::slice::from_ref(constant);
            assert_eq!(field.sign_polynomial(polynomial), Ok(*expected));
            assert_eq!(
                field.sign_polynomial_if_separated(polynomial),
                Ok(Some(*expected))
            );
            assert_eq!(
                field.is_zero_polynomial(polynomial),
                Ok(*expected == Ordering::Equal)
            );
            assert_eq!(field.signed_polynomials.len(), 1);
            assert_eq!(field.refinement_steps, 0);
            assert_eq!(field.certainty, Certainty::Exact);
        }
        assert_eq!(
            field.sign_polynomial_if_separated(&dependent),
            Ok(Some(Ordering::Greater))
        );
        assert_eq!(field.is_zero_polynomial(&dependent), Ok(false));
        assert_eq!(
            field.signed_polynomials,
            vec![(dependent, Ordering::Greater)]
        );
    }
}

/// Establish and cache the positive sign of a constant lacking an immediate sign, then reuse it
/// for the zero query without refining the root.
#[test]
fn local_constant_signs_keep_the_unresolved_native_fact_fallback() {
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        let atom = (real(2).sqrt().unwrap() + Real::one()).sin();
        let upper = &atom + real(2);
        let lower = &atom - Real::one();
        let constant = Real::diff_of_products(&Real::one(), &upper, &Real::one(), &lower) - real(3)
            + real(2).powi_i64(-3000).unwrap();
        assert!(constant.immediate_sign().is_none());
        let alpha = represented_root(
            vec![real(-2), Real::zero(), Real::one()],
            Real::one(),
            real(2),
            policy,
        );
        let mut field = LocalAlgebraicField::new(&alpha, policy).unwrap();
        let polynomial = vec![constant];
        assert_eq!(
            field.sign_polynomial_if_separated(&polynomial),
            Ok(Some(Ordering::Greater))
        );
        assert_eq!(
            field.signed_polynomials,
            vec![(polynomial.clone(), Ordering::Greater)]
        );
        assert_eq!(field.sign_polynomial(&polynomial), Ok(Ordering::Greater));
        assert_eq!(field.is_zero_polynomial(&polynomial), Ok(false));
        assert_eq!(field.refinement_steps, 0);
        assert_eq!(field.certainty, Certainty::Exact);
    }
}

/// Corrupt intervals, leading coefficients and point witnesses before projecting and isolating
/// constant fibers. Both axes must report invalid evidence.
#[test]
fn local_field_replays_stale_root_payloads_before_constant_fiber_shortcuts() {
    let valid = represented_root(
        vec![real(-2), Real::zero(), Real::one()],
        Real::one(),
        real(2),
        PredicatePolicy::STRICT,
    );
    let mut reversed = valid.clone();
    reversed.interval.lower = real(3);
    let mut zero_leading = valid;
    zero_leading.polynomial_coefficients[2] = Real::zero();
    let mut wrong_rational_witness = represented_exact_root(real(2), PredicatePolicy::STRICT);
    wrong_rational_witness.polynomial_coefficients[0] = real(-3);
    let mut outside_witness = represented_exact_root(real(2), PredicatePolicy::STRICT);
    outside_witness.interval.lower = real(3);
    outside_witness.interval.upper = real(4);
    let mut wrong_analytic_witness = represented_exact_root(Real::pi(), PredicatePolicy::STRICT);
    wrong_analytic_witness.polynomial_coefficients[0] = -Real::pi() - Real::one();
    for invalid in [
        reversed,
        zero_leading,
        wrong_rational_witness,
        outside_witness,
        wrong_analytic_witness,
    ] {
        assert!(
            invalid.is_valid(),
            "the stale cached flag is deliberately still valid"
        );
        for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
            assert!(LocalAlgebraicField::new(&invalid, policy).is_err());
            for value in [-1, 0, 1] {
                let polynomial = BivariatePolynomial::new(vec![vec![real(value)]]);
                for retained_parameter in [
                    CurveResultantParameter::First,
                    CurveResultantParameter::Second,
                ] {
                    let isolated = isolate_bivariate_fiber_roots_at_algebraic_parameter(
                        &polynomial,
                        retained_parameter,
                        &invalid,
                        &Real::zero(),
                        &Real::one(),
                        AlgebraicFiberRootIsolationConfig::default(),
                        policy,
                    );
                    assert_eq!(
                        isolated.status,
                        AlgebraicFiberRootIsolationStatus::InvalidEvidence
                    );
                    assert!(isolated.intervals.is_empty());
                    let projected = project_bivariate_fiber_at_algebraic_parameter(
                        &polynomial,
                        retained_parameter,
                        &invalid,
                        8,
                    );
                    assert_eq!(
                        projected.status,
                        AlgebraicFiberProjectionStatus::InvalidEvidence
                    );
                    assert!(projected.coefficients.is_empty());
                }
            }
        }
    }
}

/// Query a linear factor at an uncached singleton and check that the recovered point witness
/// replays.
#[test]
fn local_field_zero_test_recognizes_an_uncached_singleton() {
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        for point in [rational(1, 2), real(2).sqrt().unwrap(), Real::pi()] {
            let neighbor = &point + Real::one();
            let root = represented_root(
                vec![&point * &neighbor, -(&point + neighbor), Real::one()],
                point.clone(),
                point.clone(),
                policy,
            );
            assert!(root.exact_point_witness().is_none());
            let mut field = LocalAlgebraicField::new(&root, policy).unwrap();
            assert_eq!(field.is_zero_polynomial(&[-&point, Real::one()]), Ok(true));
            assert_eq!(field.root.exact_point_witness(), Some(&point));
            assert_eq!(
                field.is_zero_polynomial(&[Real::one() - &point, Real::one()]),
                Ok(false)
            );
            assert_eq!(field.certainty, Certainty::Exact);
        }
    }
}

/// Compare shifted diagonal counts on both axes with and without an explicit point witness for
/// the same singleton.
#[test]
fn local_fiber_count_preserves_uncached_singleton_identities() {
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        for point in [rational(1, 2), real(2).sqrt().unwrap(), Real::pi()] {
            let neighbor = &point + Real::one();
            let root = represented_root(
                vec![&point * &neighbor, -(&point + neighbor), Real::one()],
                point.clone(),
                point.clone(),
                policy,
            );
            let mut witnessed = root.clone();
            witnessed.interval.exact_root = Some(point.clone());
            assert!(algebraic_root_payload_replays_strictly(&witnessed));
            for parameter in [
                CurveResultantParameter::First,
                CurveResultantParameter::Second,
            ] {
                for shift in [Real::zero(), Real::one()] {
                    let constant = &shift - &point;
                    let polynomial = BivariatePolynomial::new(match parameter {
                        CurveResultantParameter::First => {
                            vec![vec![constant], vec![Real::one()]]
                        }
                        CurveResultantParameter::Second => vec![vec![constant, Real::one()]],
                    });
                    let count = |source| {
                        count_bivariate_fiber_roots_at_algebraic_parameter(
                            &polynomial,
                            parameter,
                            source,
                            &real(-1),
                            &Real::one(),
                            policy,
                        )
                    };
                    let expected = count(&witnessed);
                    assert_eq!(
                        expected.status,
                        if shift == Real::zero() {
                            AlgebraicFiberRootCountStatus::IdenticallyZeroFiber
                        } else {
                            AlgebraicFiberRootCountStatus::Counted
                        }
                    );
                    assert_eq!(count(&root), expected);
                }
            }
        }
    }
}

/// Refine a selector whose excluded lower endpoint is also a root. Compare the owned point with
/// an independently refined univariate isolator.
#[test]
fn local_refinement_preserves_half_open_selected_root_ownership() {
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        for selected in [Real::one(), rational(1, 2)] {
            // x(x - selected) has one owned root in (0, 1]. The zero at
            // the excluded lower endpoint must never replace it.
            let alpha = represented_root(
                vec![Real::zero(), -&selected, Real::one()],
                Real::zero(),
                Real::one(),
                policy,
            );
            let oracle = refine_isolated_univariate_polynomial_interval(
                &alpha.polynomial_coefficients,
                &alpha.interval,
                RootIsolationConfig {
                    policy,
                    max_interval_width: None,
                    max_refinement_steps: 4,
                },
            );
            assert_eq!(
                oracle.refined_interval.unwrap().exact_root,
                Some(selected.clone())
            );
            let mut field = LocalAlgebraicField::new(&alpha, policy).unwrap();
            assert_eq!(
                field.sign_polynomial(&[-(&selected * rational(1, 2)), Real::one()]),
                Ok(Ordering::Greater)
            );
            assert_eq!(field.root.exact_point_witness(), Some(&selected));
            assert!(algebraic_root_payload_replays_strictly(&field.root));
            assert_eq!(field.certainty, Certainty::Exact);
        }
    }
}

/// Count a diagonal fiber over a half-open selector on either axis. Only the interval around the
/// owned positive root contains a solution.
#[test]
fn local_fiber_count_preserves_half_open_selected_root_ownership() {
    let diagonal =
        BivariatePolynomial::new(vec![vec![Real::zero(), -Real::one()], vec![Real::one()]]);
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        for selected in [Real::one(), rational(1, 2)] {
            let alpha = represented_root(
                vec![Real::zero(), -&selected, Real::one()],
                Real::zero(),
                Real::one(),
                policy,
            );
            for parameter in [
                CurveResultantParameter::First,
                CurveResultantParameter::Second,
            ] {
                for (lower, upper, count) in [
                    (&selected * rational(3, 4), &selected * rational(5, 4), 1),
                    (-(&selected * rational(1, 4)), &selected * rational(1, 4), 0),
                ] {
                    let report = count_bivariate_fiber_roots_at_algebraic_parameter(
                        &diagonal, parameter, &alpha, &lower, &upper, policy,
                    );
                    assert_eq!(report.status, AlgebraicFiberRootCountStatus::Counted);
                    assert_eq!(report.distinct_root_count, Some(count));
                    assert_eq!(report.certainty, Certainty::Exact);
                }
            }
        }
    }
}

/// Refine rational, radical and π-valued selectors to replayable singletons. An already witnessed
/// point must require zero further steps.
#[test]
fn local_refinement_preserves_exact_point_payloads() {
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        for selected in [rational(1, 2), real(2).sqrt().unwrap(), Real::pi()] {
            for (polynomial, upper) in [
                (vec![-&selected, Real::one()], selected.clone()),
                (vec![-&selected, Real::one()], &selected + Real::one()),
                (
                    vec![&selected * &selected, -(&selected * real(2)), Real::one()],
                    &selected + Real::one(),
                ),
            ] {
                let alpha = represented_root(polynomial, &selected - Real::one(), upper, policy);
                let mut field = LocalAlgebraicField::new(&alpha, policy).unwrap();
                field.refine_root().unwrap();
                let witness = field.root.exact_point_witness().unwrap();
                assert_eq!(
                    compare_reals(witness, &selected, PredicatePolicy::STRICT).value(),
                    Some(Ordering::Equal)
                );
                assert_eq!(witness.exact_rational_ref(), selected.exact_rational_ref());
                assert!(algebraic_root_payload_replays_strictly(&field.root));
                assert_eq!(field.certainty, Certainty::Exact);
            }
            let alpha = represented_exact_root(selected, policy);
            let mut field = LocalAlgebraicField::new(&alpha, policy).unwrap();
            field.refine_root().unwrap();
            assert_eq!(field.root, alpha);
            assert_eq!(field.refinement_steps, 0);
        }
    }
}

/// Refine by sign change to a nested quadratic point and replay its exact certificate under both
/// predicate policies.
#[test]
fn local_sign_refinement_retains_nested_quadratic_root_certificates() {
    let half = rational(1, 2);
    let alpha = half.clone().sqrt().unwrap();
    let selected = -half + (&alpha + rational(1, 4)).sqrt().unwrap();
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        for (scale, upper, steps) in [
            (Real::one(), &selected + rational(1, 8), 1),
            (Real::pi(), &selected + rational(1, 8), 1),
            (-Real::pi(), &selected + rational(1, 8), 1),
            (-Real::pi(), selected.clone(), 0),
        ] {
            let root = represented_root(
                vec![-&alpha * &scale, scale.clone(), scale],
                &selected - rational(1, 8),
                upper,
                policy,
            );
            let mut field = LocalAlgebraicField::new(&root, policy).unwrap();
            assert_eq!(field.refine_root_by_sign_change(1), Ok(true));
            let witness = field.root.exact_point_witness().unwrap();
            assert_eq!(
                compare_reals(witness, &selected, PredicatePolicy::STRICT).value(),
                Some(Ordering::Equal)
            );
            assert!(algebraic_root_payload_replays_strictly(&field.root));
            assert_eq!(field.refinement_steps, steps);
            assert_eq!(field.certainty, Certainty::Exact);
        }
    }
}

/// Count distinct roots of a quartic with a repeated selected factor on three intervals under
/// either sign of the polynomial.
#[test]
fn sturm_rows_preserve_variations_and_repeated_roots() {
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        for scale_sign in [-1_i64, 1] {
            let root = represented_root(
                vec![real(-2), Real::zero(), Real::one()],
                Real::one(),
                real(2),
                policy,
            );
            let mut field = LocalAlgebraicField::new(&root, policy).unwrap();
            let element =
                |coefficients| LocalFieldElement::from_polynomial(coefficients, &field).unwrap();
            let one = element(vec![Real::one()]);
            let selected_factor = vec![element(vec![Real::zero(), real(-1)]), one.clone()];
            let mut polynomial = vec![element(vec![real(-scale_sign), real(scale_sign)])];
            // Either sign of (alpha-1)*(u+1/2)*(u-alpha)^2*(u-3).
            // Positive row scaling must retain all three distinct roots.
            for factor in [
                vec![element(vec![rational(1, 2)]), one.clone()],
                selected_factor.clone(),
                selected_factor,
                vec![element(vec![real(-3)]), one],
            ] {
                polynomial =
                    local_image_polynomial_multiply(&polynomial, &factor, &mut field).unwrap();
            }
            let sequence = local_sturm_sequence(polynomial, &mut field).unwrap();
            for (lower, upper, expected) in [
                (real(-1), real(4), 3),
                (Real::zero(), real(2), 1),
                (rational(3, 2), real(2), 0),
            ] {
                assert!(
                    matches!(count_local_sturm_sequence_roots(&sequence, &lower, &upper, &mut field).unwrap(), LocalRootCountOutcome::Counted { count, .. } if count == expected)
                );
            }
            assert_eq!(field.certainty, Certainty::Exact);
        }
    }
}

/// Invert 2⁵⁰⁰⁰ + √2 and compare both reduced coefficients with the exact conjugate divided by
/// the norm.
#[test]
fn local_division_preserves_wide_exact_quotients_beyond_modular_reconstruction() {
    let wide = Real::from(hyperreal::Rational::from_bigint(
        num::BigInt::from(1) << 5000,
    ));
    let norm = &wide * &wide - real(2);
    let expected = vec![(&wide / &norm).unwrap(), (real(-1) / &norm).unwrap()];
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        let root = represented_root(
            vec![real(-2), Real::zero(), Real::one()],
            Real::one(),
            real(2),
            policy,
        );
        let mut field = LocalAlgebraicField::new(&root, policy).unwrap();
        let one = LocalFieldElement::from_polynomial(vec![Real::one()], &field).unwrap();
        let divisor =
            LocalFieldElement::from_polynomial(vec![wide.clone(), Real::one()], &field).unwrap();
        let quotient = one.divide(&divisor, &mut field).unwrap();
        assert!(quotient.denominator.is_none());
        assert_eq!(quotient.numerator, expected);
        assert_eq!(field.certainty, Certainty::Exact);
    }
}

/// Verify an inverse with radical base coefficients by multiplication in the selected field and
/// replay the root certificate.
#[test]
fn local_division_preserves_arbitrary_exact_base_coefficients() {
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        let radical = real(2).sqrt().unwrap();
        let root = represented_root(
            vec![-radical, Real::zero(), Real::one()],
            Real::one(),
            real(2),
            policy,
        );
        let mut field = LocalAlgebraicField::new(&root, policy).unwrap();
        let divisor =
            LocalFieldElement::from_polynomial(vec![Real::one(), Real::one()], &field).unwrap();
        let one = LocalFieldElement::from_polynomial(vec![Real::one()], &field).unwrap();
        let inverse = one.divide(&divisor, &mut field).unwrap();
        assert!(inverse.denominator.is_none());
        assert!(
            divisor
                .multiply(&inverse, &field)
                .unwrap()
                .subtract(&one, &field)
                .unwrap()
                .is_zero(&mut field)
                .unwrap()
        );
        assert_eq!(field.certainty, Certainty::Exact);
        assert!(algebraic_root_payload_replays_strictly(&field.root));
    }
}

/// Remove foreign factors to obtain finite inverses. Recheck an older field value and require
/// division at a selected zero to fail.
#[test]
fn local_division_removes_only_foreign_factors_and_reuses_older_values() {
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        for modulus in [
            vec![real(6), real(-2), real(-3), Real::one()],
            vec![
                real(54),
                real(-54),
                real(-9),
                real(25),
                real(-9),
                Real::one(),
            ],
        ] {
            // (alpha^2-2)*(alpha-3)^k at alpha=sqrt(2), k=1 or 3.
            let root = represented_root(modulus.clone(), Real::one(), real(2), policy);
            let mut field = LocalAlgebraicField::new(&root, policy).unwrap();
            let old_zero = LocalFieldElement::from_polynomial(
                vec![real(-2), Real::zero(), Real::one()],
                &field,
            )
            .unwrap();
            let denominator =
                LocalFieldElement::from_polynomial(vec![real(-3), Real::one()], &field).unwrap();
            let one = LocalFieldElement::from_polynomial(vec![Real::one()], &field).unwrap();
            let inverse = one.divide(&denominator, &mut field).unwrap();
            assert!(inverse.denominator.is_none());
            assert_eq!(field.modulus().len(), 3);
            assert!(algebraic_root_payload_replays_strictly(&field.root));
            assert!(old_zero.is_zero(&mut field).unwrap());
            assert_eq!(
                denominator.multiply(&inverse, &field).unwrap().numerator,
                vec![Real::one()]
            );
            let modulus = field.modulus().to_vec();
            for _ in 0..8 {
                let inverse = one.divide(&denominator, &mut field).unwrap();
                assert!(inverse.denominator.is_none());
                assert_eq!(field.modulus(), &modulus);
                assert!(inverse.numerator.len() < modulus.len());
            }
            assert_eq!(field.certainty, Certainty::Exact);
        }

        // At the other selected root, that same factor is zero and must
        // remain part of the field's meaning instead of being saturated.
        let root = represented_root(
            vec![real(6), real(-2), real(-3), Real::one()],
            rational(5, 2),
            rational(7, 2),
            policy,
        );
        let mut field = LocalAlgebraicField::new(&root, policy).unwrap();
        let one = LocalFieldElement::from_polynomial(vec![Real::one()], &field).unwrap();
        let zero = LocalFieldElement::from_polynomial(vec![real(-3), Real::one()], &field).unwrap();
        assert!(matches!(
            one.divide(&zero, &mut field),
            Err(LocalFieldError::DivisionByZero)
        ));
        assert_eq!(field.modulus().len(), 4);
    }
}

/// Divide a constructed product to recover a quadratic quotient with zero linear term and reduced
/// algebraic leading coefficient.
#[test]
fn local_exact_division_preserves_skipped_degrees_and_reduced_coefficients() {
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
    let two =
        LocalFieldElement::from_polynomial(vec![real(2)], &field).expect("integer coefficient");
    let retained_root = LocalFieldElement::from_polynomial(vec![Real::zero(), Real::one()], &field)
        .expect("retained root coefficient");
    let half_root = retained_root
        .divide(&two, &mut field)
        .expect("nonzero rational denominator");
    assert!(half_root.denominator.is_none());

    let divisor = vec![one.clone(), one.clone()];
    let expected = vec![
        one,
        LocalFieldElement::constant(Real::zero()).unwrap(),
        half_root,
    ];
    let dividend =
        local_image_polynomial_multiply(&divisor, &expected, &mut field).expect("exact product");
    let quotient = local_polynomial_divide_exact(dividend, &divisor, &mut field)
        .expect("the generated product divides exactly");

    assert_eq!(quotient.len(), expected.len());
    assert!(quotient[0].denominator.is_none());
    assert!(quotient[1].denominator.is_none());
    assert!(quotient[2].denominator.is_none());
    for (actual, expected) in quotient.iter().zip(&expected) {
        assert!(
            actual
                .subtract(expected, &field)
                .expect("local difference")
                .is_zero(&mut field)
                .expect("decidable local identity")
        );
    }
    assert_eq!(field.certainty, Certainty::Exact);
}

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
    let determinant = local_polynomial_matrix_determinant(&entries, 2, None, &mut field)
        .expect("valid two-by-two determinant");

    assert_eq!(determinant.len(), 1);
    assert_eq!(determinant[0].numerator, vec![real(-2)]);
    assert!(determinant[0].denominator.is_none());
    assert_eq!(field.certainty, Certainty::Exact);
    assert!(matches!(
        local_polynomial_matrix_determinant(&entries[..3], 2, None, &mut field),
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
    let product = local_image_polynomial_multiply(&sparse, &sparse, &mut field)
        .expect("sparse local convolution");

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

/// Reduce a coordinate of a degree-135 tower to the correlated degree-nine base value and
/// distinguish a residual that still depends on the fiber.
#[test]
fn rational_fiber_reduction_preserves_degree_fifteen_correlation() {
    // alpha^9 = 1/2 and 32768*u^15 = alpha make u a global degree-135
    // scalar. The correlated coordinate 3/5 + 32768*u^15 nevertheless
    // remains the degree-nine retained-field value 3/5 + alpha.
    let mut retained_polynomial = vec![Real::zero(); 10];
    retained_polynomial[0] = -rational(1, 2);
    retained_polynomial[9] = Real::one();
    let mut fiber_row = vec![Real::zero(); 16];
    fiber_row[15] = real(32_768);
    let fiber = BivariatePolynomial::new(vec![fiber_row.clone(), vec![real(-1)]]);
    let mut numerator_row = fiber_row;
    numerator_row[0] = rational(3, 5);
    let numerator = BivariatePolynomial::new(vec![numerator_row]);
    let denominator = BivariatePolynomial::new(vec![vec![Real::one()]]);
    let dependent = BivariatePolynomial::new(vec![vec![Real::zero(), Real::one()]]);
    let shared_denominator = BivariatePolynomial::new(vec![vec![Real::one(), Real::one()]]);
    let shared_numerator =
        BivariatePolynomial::new(vec![vec![real(3), real(3)], vec![Real::one(), Real::one()]]);

    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        let alpha = represented_root(
            retained_polynomial.clone(),
            rational(9, 10),
            Real::one(),
            policy,
        );
        let report = reduce_bivariate_rational_function_at_algebraic_parameter(
            &fiber,
            &numerator,
            &denominator,
            CurveResultantParameter::First,
            &alpha,
            policy,
        );
        assert_eq!(
            report.status,
            AlgebraicFiberRationalReductionStatus::ReducedToRetainedField
        );
        assert_eq!(
            report.numerator_coefficients,
            vec![rational(3, 5), Real::one()]
        );
        assert_eq!(report.denominator_coefficients, vec![Real::one()]);
        assert_eq!(report.certainty, Certainty::Exact);

        let dependent = reduce_bivariate_rational_function_at_algebraic_parameter(
            &fiber,
            &dependent,
            &denominator,
            CurveResultantParameter::First,
            &alpha,
            policy,
        );
        assert_eq!(
            dependent.status,
            AlgebraicFiberRationalReductionStatus::FiberDependent
        );
        assert_eq!(dependent.certainty, Certainty::Exact);

        let shared = reduce_bivariate_rational_function_at_algebraic_parameter(
            &fiber,
            &shared_numerator,
            &shared_denominator,
            CurveResultantParameter::First,
            &alpha,
            policy,
        );
        assert_eq!(
            shared.status,
            AlgebraicFiberRationalReductionStatus::ReducedToRetainedField
        );
        assert_eq!(shared.numerator_coefficients, vec![real(3), Real::one()]);
        assert_eq!(shared.denominator_coefficients, vec![Real::one()]);
        assert_eq!(shared.certainty, Certainty::Exact);
    }
}

/// Distinguish zero numerators, zero denominators and fiber-dependent residues for ragged
/// coefficient rows in either orientation.
#[test]
fn rational_fiber_reduction_preserves_ragged_zero_and_dependent_residuals() {
    let zero = BivariatePolynomial::new(vec![vec![Real::zero()]]);

    let first_fiber = BivariatePolynomial::new(vec![
        vec![Real::zero(), Real::zero(), Real::zero(), Real::one()],
        vec![real(-1)],
    ]);
    let first_denominator = BivariatePolynomial::new(vec![
        vec![real(4), real(4), real(4)],
        vec![real(2), real(2), real(2)],
    ]);
    let first_dependent = BivariatePolynomial::new(vec![vec![Real::zero(), Real::one()]]);

    let second_fiber = BivariatePolynomial::new(vec![
        vec![Real::zero(), real(-1)],
        vec![],
        vec![],
        vec![Real::one()],
    ]);
    let second_denominator = BivariatePolynomial::new(vec![
        vec![real(4), real(2)],
        vec![real(4), real(2)],
        vec![real(4), real(2)],
    ]);
    let second_dependent = BivariatePolynomial::new(vec![vec![Real::zero()], vec![Real::one()]]);

    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        let irreducible = represented_root(
            vec![real(-2), Real::zero(), Real::one()],
            Real::one(),
            real(2),
            policy,
        );
        let reducible = represented_root(
            vec![real(6), real(-2), real(-3), Real::one()],
            Real::one(),
            real(2),
            policy,
        );
        for alpha in [&irreducible, &reducible] {
            for (fiber, denominator, dependent, retained_parameter) in [
                (
                    &first_fiber,
                    &first_denominator,
                    &first_dependent,
                    CurveResultantParameter::First,
                ),
                (
                    &second_fiber,
                    &second_denominator,
                    &second_dependent,
                    CurveResultantParameter::Second,
                ),
            ] {
                let reduced_zero = reduce_bivariate_rational_function_at_algebraic_parameter(
                    fiber,
                    &zero,
                    denominator,
                    retained_parameter,
                    alpha,
                    policy,
                );
                assert_eq!(
                    reduced_zero.status,
                    AlgebraicFiberRationalReductionStatus::ReducedToRetainedField
                );
                assert_eq!(reduced_zero.numerator_coefficients, vec![Real::zero()]);
                assert_eq!(reduced_zero.denominator_coefficients, vec![Real::one()]);
                assert_eq!(reduced_zero.certainty, Certainty::Exact);

                let fiber_dependent = reduce_bivariate_rational_function_at_algebraic_parameter(
                    fiber,
                    dependent,
                    &BivariatePolynomial::new(vec![vec![Real::one()]]),
                    retained_parameter,
                    alpha,
                    policy,
                );
                assert_eq!(
                    fiber_dependent.status,
                    AlgebraicFiberRationalReductionStatus::FiberDependent
                );

                let zero_denominator = reduce_bivariate_rational_function_at_algebraic_parameter(
                    fiber,
                    dependent,
                    &zero,
                    retained_parameter,
                    alpha,
                    policy,
                );
                assert_eq!(
                    zero_denominator.status,
                    AlgebraicFiberRationalReductionStatus::ZeroDenominator
                );
            }
        }
    }
}

/// Remove a certified radical zero during content division and verify the surviving linear image
/// through public projection.
#[test]
fn primitive_local_image_content_accepts_policy_certified_zero_remainders() {
    let sqrt_two = real(2).sqrt().expect("positive square root");
    let sqrt_three = real(3).sqrt().expect("positive square root");
    let sum = &sqrt_two + &sqrt_three;
    let radical_zero =
        &sum * &sum - (real(5) + real(2) * real(6).sqrt().expect("positive square root"));

    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        let alpha = represented_root(
            vec![real(-2), Real::zero(), Real::one()],
            Real::one(),
            real(2),
            policy,
        );
        let mut field = LocalAlgebraicField::new(&alpha, policy).expect("valid local field");
        let image = vec![
            LocalFieldElement::from_polynomial(vec![Real::one(), Real::one()], &field)
                .expect("reduced first coefficient"),
            LocalFieldElement::from_polynomial(
                vec![Real::one() + radical_zero.clone(), Real::one()],
                &field,
            )
            .expect("reduced second coefficient"),
        ];

        let primitive = primitive_local_image_coefficients(image, &mut field)
            .expect("the exact common content should divide both coefficients")
            .expect("the image is not identically zero");
        assert_eq!(primitive, vec![vec![Real::one()], vec![Real::one()]]);
        assert_eq!(field.certainty, Certainty::Exact);

        // u = alpha and (1 + u)(1 + z) + radical_zero = 0 reduce to
        // the primitive image relation 1 + z = 0. Exercise the public
        // projection boundary, not only its local content helper.
        let fiber = BivariatePolynomial::new(vec![vec![Real::zero(), Real::one()], vec![real(-1)]]);
        let image = BivariatePolynomial::new(vec![
            vec![Real::one() + radical_zero.clone(), Real::one()],
            vec![Real::one(), Real::one()],
        ]);
        let report = project_algebraic_fiber_polynomial_image(
            &fiber,
            CurveResultantParameter::First,
            &image,
            CurveResultantParameter::Second,
            &alpha,
            AlgebraicFiberPolynomialImageProjectionConfig {
                max_fiber_degree: 1,
                max_retained_degree: 2,
                max_image_degree_bound: 1,
            },
            policy,
        );
        assert_eq!(
            report.status,
            AlgebraicFiberPolynomialImageProjectionStatus::Constructed
        );
        assert_eq!(report.coefficients, vec![Real::one(), Real::one()]);
        assert_eq!(report.certainty, Certainty::Exact);
    }
}

/// Leave content division undecided when strict scalar predicates cannot certify a trigonometric
/// zero remainder.
#[test]
fn primitive_local_image_content_rejects_unsupported_zero_remainders() {
    let sine = real(1).sin();
    let cosine = real(1).cos();
    let unsupported_zero = &sine * &sine + &cosine * &cosine - Real::one();
    assert_eq!(unsupported_zero.zero_status(), ZeroKnowledge::Unknown);

    let policy = PredicatePolicy::STRICT;
    let alpha = represented_root(
        vec![real(-2), Real::zero(), Real::one()],
        Real::one(),
        real(2),
        policy,
    );
    let mut field = LocalAlgebraicField::new(&alpha, policy).expect("valid local field");
    let image = vec![
        LocalFieldElement::from_polynomial(vec![Real::one(), Real::one()], &field)
            .expect("reduced first coefficient"),
        LocalFieldElement::from_polynomial(
            vec![Real::one() + unsupported_zero, Real::one()],
            &field,
        )
        .expect("reduced second coefficient"),
    ];

    assert_eq!(
        primitive_local_image_coefficients(image, &mut field),
        Err(LocalFieldError::Undecided)
    );
}

/// Project a cubic fiber of √2 under a quadratic image relation. Check the degree-six global
/// polynomial, the local relation and the degree-limit report.
#[test]
fn polynomial_fiber_image_projects_a_nonsquare_radical_relation_directly() {
    // alpha^2 = 2, u^3 = alpha, and z^2 = 1 + u^2 imply
    // (z^2 - 1)^3 - 2 = 0. The construction must eliminate the complete
    // tower without first representing the degree-six scalar u.
    let fiber = BivariatePolynomial::new(vec![
        vec![Real::zero(), Real::zero(), Real::zero(), Real::one()],
        vec![real(-1)],
    ]);
    let image = BivariatePolynomial::new(vec![
        vec![real(-1), Real::zero(), Real::one()],
        vec![Real::zero()],
        vec![real(-1)],
    ]);
    let expected = vec![
        real(-3),
        Real::zero(),
        real(3),
        Real::zero(),
        real(-3),
        Real::zero(),
        Real::one(),
    ];
    // Local primitive normalization is projective; alpha^2 reduces to 2
    // in the retained field before this relation is exported.
    let expected_retained = BivariatePolynomial::new(vec![vec![
        Real::one(),
        Real::zero(),
        real(-1),
        Real::zero(),
        Real::one(),
        Real::zero(),
        rational(-1, 3),
    ]]);

    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        let alpha = represented_root(
            vec![real(-2), Real::zero(), Real::one()],
            Real::one(),
            real(2),
            policy,
        );
        let report = project_algebraic_fiber_polynomial_image(
            &fiber,
            CurveResultantParameter::First,
            &image,
            CurveResultantParameter::Second,
            &alpha,
            AlgebraicFiberPolynomialImageProjectionConfig {
                max_fiber_degree: 3,
                max_retained_degree: 2,
                max_image_degree_bound: 6,
            },
            policy,
        );
        assert_eq!(
            report.status,
            AlgebraicFiberPolynomialImageProjectionStatus::Constructed
        );
        assert_eq!(report.fiber_degree, 3);
        assert_eq!(report.image_degree_bound, 6);
        assert_eq!(report.coefficients, expected);
        assert_eq!(report.retained_relation, Some(expected_retained.clone()));
        assert_eq!(report.certainty, Certainty::Exact);

        let retained = project_algebraic_fiber_polynomial_image_relation(
            &fiber,
            CurveResultantParameter::First,
            &image,
            CurveResultantParameter::Second,
            &alpha,
            AlgebraicFiberPolynomialImageProjectionConfig {
                max_fiber_degree: 3,
                max_retained_degree: 2,
                max_image_degree_bound: 6,
            },
            policy,
        );
        assert_eq!(
            retained.status,
            AlgebraicFiberPolynomialImageProjectionStatus::Constructed
        );
        assert!(retained.coefficients.is_empty());
        assert_eq!(retained.retained_relation, Some(expected_retained.clone()));
        assert_eq!(retained.certainty, Certainty::Exact);

        let bounded = project_algebraic_fiber_polynomial_image(
            &fiber,
            CurveResultantParameter::First,
            &image,
            CurveResultantParameter::Second,
            &alpha,
            AlgebraicFiberPolynomialImageProjectionConfig {
                max_fiber_degree: 3,
                max_retained_degree: 2,
                max_image_degree_bound: 5,
            },
            policy,
        );
        assert_eq!(
            bounded.status,
            AlgebraicFiberPolynomialImageProjectionStatus::DegreeLimitExceeded
        );
        assert_eq!(bounded.image_degree_bound, 6);
    }
}

/// Project the identity on the selected fiber and check that the local equation retains its
/// linear dependence on the base coordinate.
#[test]
fn polynomial_fiber_image_retains_base_parameter_axis() {
    // u=alpha and z=u must remain z-alpha over the selected base instead
    // of being flattened immediately to the global z^2-2 eliminant.
    let fiber = BivariatePolynomial::new(vec![vec![Real::zero(), Real::one()], vec![real(-1)]]);
    let image = BivariatePolynomial::new(vec![vec![Real::zero(), Real::one()], vec![real(-1)]]);
    let expected = BivariatePolynomial::new(vec![vec![Real::zero(), Real::one()], vec![real(-1)]]);
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        let alpha = represented_root(
            vec![real(-2), Real::zero(), Real::one()],
            Real::one(),
            real(2),
            policy,
        );
        let report = project_algebraic_fiber_polynomial_image_relation(
            &fiber,
            CurveResultantParameter::First,
            &image,
            CurveResultantParameter::Second,
            &alpha,
            AlgebraicFiberPolynomialImageProjectionConfig {
                max_fiber_degree: 1,
                max_retained_degree: 2,
                max_image_degree_bound: 1,
            },
            policy,
        );
        assert_eq!(
            report.status,
            AlgebraicFiberPolynomialImageProjectionStatus::Constructed
        );
        assert_eq!(report.retained_relation, Some(expected.clone()));
        assert!(report.coefficients.is_empty());
        assert_eq!(report.certainty, Certainty::Exact);
    }
}

/// Enforce the image degree limit after exact cancellation of a leading coefficient and preserve
/// the degree when zero has only terminal evidence.
#[test]
fn polynomial_fiber_image_trims_only_strictly_exact_zero_degree() {
    let positive = crate::test_support::exact_normal_positive();
    let normalized_zero = real(2).powi_i64(-3000).unwrap() - positive.clone();
    let fiber = BivariatePolynomial::new(vec![vec![Real::zero(), Real::one()], vec![real(-1)]]);
    let relation = |trailing| {
        BivariatePolynomial::new(vec![
            vec![Real::zero(), Real::one(), trailing],
            vec![real(-1)],
        ])
    };
    let alpha = represented_root(
        vec![real(-2), Real::zero(), Real::one()],
        Real::one(),
        real(2),
        PredicatePolicy::STRICT,
    );
    let config = AlgebraicFiberPolynomialImageProjectionConfig {
        max_fiber_degree: 1,
        max_retained_degree: 2,
        max_image_degree_bound: 1,
    };

    assert_eq!(
        normalize_projective_image_polynomial(vec![Real::one(), normalized_zero.clone(),]),
        vec![Real::one()]
    );
    let retained = local_image_retained_relation(vec![
        vec![Real::one()],
        vec![Real::zero()],
        vec![normalized_zero.clone()],
    ])
    .unwrap();
    assert_eq!(retained.coefficients, vec![vec![Real::one()]]);

    let report = project_algebraic_fiber_polynomial_image(
        &fiber,
        CurveResultantParameter::First,
        &relation(normalized_zero),
        CurveResultantParameter::Second,
        &alpha,
        config,
        PredicatePolicy::STRICT,
    );
    assert_eq!(
        report.status,
        AlgebraicFiberPolynomialImageProjectionStatus::Constructed
    );
    assert_eq!(report.image_degree_bound, 1);
    assert_eq!(
        report.coefficients,
        vec![real(-2), Real::zero(), Real::one()]
    );

    let terminal_zero = crate::test_support::terminal_zero();
    assert_eq!(
        normalize_projective_image_polynomial(vec![Real::one(), terminal_zero.clone()]).len(),
        2
    );
    assert_eq!(
        local_image_retained_relation(vec![
            vec![Real::one()],
            vec![Real::zero()],
            vec![terminal_zero.clone()],
        ])
        .unwrap()
        .coefficients[0]
            .len(),
        3
    );
    for trailing in [positive, terminal_zero] {
        let retained = project_algebraic_fiber_polynomial_image(
            &fiber,
            CurveResultantParameter::First,
            &relation(trailing),
            CurveResultantParameter::Second,
            &alpha,
            config,
            PredicatePolicy::STRICT,
        );
        assert_eq!(
            retained.status,
            AlgebraicFiberPolynomialImageProjectionStatus::DegreeLimitExceeded
        );
        assert_eq!(retained.image_degree_bound, 2);
    }
}

/// Remove a repeated zero-image component and verify its factor record and the remaining local
/// and global image relations.
#[test]
fn polynomial_fiber_image_saturates_an_identically_zero_source_conjugate() {
    // F=(u-alpha)(u-1)^2. The image G=(u-1)(z-u) vanishes for every z on
    // the unrelated repeated u=1 source component, so the raw resultant
    // is zero. Saturation must remove the whole primary component, retain
    // it explicitly, and project the residual selected image instead of
    // discarding every z root.
    let fiber = BivariatePolynomial::new(vec![
        vec![Real::zero(), Real::one(), real(-2), Real::one()],
        vec![real(-1), real(2), real(-1)],
    ]);
    let image = BivariatePolynomial::new(vec![
        vec![Real::zero(), real(-1)],
        vec![Real::one(), Real::one()],
        vec![real(-1)],
    ]);
    let expected_factor = BivariatePolynomial::new(vec![vec![Real::one(), real(-2), Real::one()]]);
    let expected_retained = BivariatePolynomial::new(vec![
        vec![real(-2), real(-1)],
        vec![Real::one(), Real::one()],
    ]);
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        let alpha = represented_root(
            vec![real(-2), Real::zero(), Real::one()],
            Real::one(),
            real(2),
            policy,
        );
        let config = AlgebraicFiberPolynomialImageProjectionConfig {
            max_fiber_degree: 3,
            max_retained_degree: 2,
            max_image_degree_bound: 3,
        };
        let retained = project_algebraic_fiber_polynomial_image_relation(
            &fiber,
            CurveResultantParameter::First,
            &image,
            CurveResultantParameter::Second,
            &alpha,
            config,
            policy,
        );
        assert_eq!(
            retained.status,
            AlgebraicFiberPolynomialImageProjectionStatus::Constructed
        );
        assert_eq!(
            retained.identically_zero_fiber_factor,
            Some(expected_factor.clone())
        );
        assert_eq!(retained.retained_relation, Some(expected_retained.clone()));
        assert!(retained.coefficients.is_empty());
        assert_eq!(retained.certainty, Certainty::Exact);

        let global = project_algebraic_fiber_polynomial_image(
            &fiber,
            CurveResultantParameter::First,
            &image,
            CurveResultantParameter::Second,
            &alpha,
            config,
            policy,
        );
        assert_eq!(
            global.status,
            AlgebraicFiberPolynomialImageProjectionStatus::Constructed
        );
        assert_eq!(
            global.identically_zero_fiber_factor,
            Some(expected_factor.clone())
        );
        assert_eq!(global.retained_relation, Some(expected_retained.clone()));
        assert_eq!(
            global.coefficients,
            vec![real(-2), Real::zero(), Real::one()]
        );
        assert_eq!(global.certainty, Certainty::Exact);
    }
}

/// Saturate all four copies of a foreign fiber component that occurs only once in the content of
/// the image coefficients.
#[test]
fn polynomial_fiber_image_saturates_a_fourfold_multicoefficient_component() {
    // F=(u-alpha)(u-1)^4 and every z coefficient of G=(u-1)Q shares the
    // unrelated u=1 component. Saturation must remove all four source
    // multiplicities even though the image content contains it once.
    let fiber = BivariatePolynomial::new(vec![
        vec![real(0), real(1), real(-4), real(6), real(-4), real(1)],
        vec![real(-1), real(4), real(-6), real(4), real(-1)],
    ]);
    let image = BivariatePolynomial::new(vec![
        vec![real(-1), real(-1), real(0), real(-1)],
        vec![real(1), real(0), real(-1), real(1)],
        vec![real(-1), real(1), real(1)],
        vec![real(1)],
    ]);
    let expected_factor =
        BivariatePolynomial::new(vec![vec![real(1), real(-4), real(6), real(-4), real(1)]]);
    let irreducible_retained = BivariatePolynomial::new(vec![
        vec![real(-3), real(1), real(2), real(-1)],
        vec![real(3), real(0), real(-1), real(1)],
    ]);
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        for (defining, lower, upper, expected_retained) in [
            (
                vec![real(-2), Real::zero(), Real::one()],
                Real::one(),
                real(2),
                irreducible_retained.clone(),
            ),
            (
                vec![real(6), real(-2), real(-3), real(1)],
                rational(7, 5),
                rational(3, 2),
                BivariatePolynomial::new(vec![
                    vec![real(-7), real(-1), real(0), real(-1)],
                    vec![real(3), real(0), real(-1), real(1)],
                    vec![real(2), real(1), real(1)],
                ]),
            ),
        ] {
            let alpha = represented_root(defining, lower, upper, policy);
            let report = project_algebraic_fiber_polynomial_image_relation(
                &fiber,
                CurveResultantParameter::First,
                &image,
                CurveResultantParameter::Second,
                &alpha,
                AlgebraicFiberPolynomialImageProjectionConfig {
                    max_fiber_degree: 5,
                    max_retained_degree: 3,
                    max_image_degree_bound: 15,
                },
                policy,
            );
            assert_eq!(
                report.status,
                AlgebraicFiberPolynomialImageProjectionStatus::Constructed
            );
            assert_eq!(
                report.identically_zero_fiber_factor,
                Some(expected_factor.clone())
            );
            assert_eq!(report.retained_relation, Some(expected_retained));
            assert!(report.coefficients.is_empty());
            assert_eq!(report.certainty, Certainty::Exact);
        }
    }
}

/// Compose degrees nine and fifteen and compare every coefficient of the resulting monic
/// degree-135 image with direct substitution.
#[test]
fn polynomial_fiber_image_preserves_a_degree_135_selected_tower() {
    let mut retained_polynomial = vec![Real::zero(); 10];
    retained_polynomial[0] = -rational(1, 2);
    retained_polynomial[9] = Real::one();
    let mut fiber_row = vec![Real::zero(); 16];
    fiber_row[15] = real(32_768);
    let fiber = BivariatePolynomial::new(vec![fiber_row, vec![real(-1)]]);
    let image = BivariatePolynomial::new(vec![vec![Real::zero(), Real::one()], vec![real(-1)]]);
    let mut denominator = real(2);
    for _ in 0..9 {
        denominator *= real(32_768);
    }
    let expected_constant = -(Real::one() / denominator).unwrap();

    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        let alpha = represented_root(
            retained_polynomial.clone(),
            rational(9, 10),
            Real::one(),
            policy,
        );
        let report = project_algebraic_fiber_polynomial_image(
            &fiber,
            CurveResultantParameter::First,
            &image,
            CurveResultantParameter::Second,
            &alpha,
            AlgebraicFiberPolynomialImageProjectionConfig {
                max_fiber_degree: 15,
                max_retained_degree: 9,
                max_image_degree_bound: 15,
            },
            policy,
        );
        assert_eq!(
            report.status,
            AlgebraicFiberPolynomialImageProjectionStatus::Constructed
        );
        assert_eq!(report.fiber_degree, 15);
        assert_eq!(report.image_degree_bound, 15);
        assert_eq!(report.coefficients.len(), 136);
        assert_eq!(report.coefficients[0], expected_constant);
        assert!(
            report.coefficients[1..135]
                .iter()
                .all(|coefficient| coefficient == &Real::zero())
        );
        assert_eq!(report.coefficients[135], Real::one());
        assert_eq!(report.certainty, Certainty::Exact);
    }
}

/// Project the diagonal over a quadratic base and check its norm up to a nonzero scalar,
/// including both conjugate roots.
#[test]
fn quotient_ring_fiber_projection_retains_the_complete_norm_roots() {
    // For 2 alpha^2 - 1 = 0 and F(alpha, y) = y - alpha, the norm is a
    // nonzero scalar multiple of 2 y^2 - 1.
    let polynomial = BivariatePolynomial::new(vec![vec![real(0), real(1)], vec![real(-1)]]);
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        let alpha = represented_root(
            vec![real(-1), real(0), real(2)],
            rational(2, 3),
            rational(3, 4),
            policy,
        );
        let report = project_bivariate_fiber_at_algebraic_parameter(
            &polynomial,
            CurveResultantParameter::First,
            &alpha,
            8,
        );
        assert_eq!(report.status, AlgebraicFiberProjectionStatus::Constructed);
        assert_eq!(report.coefficients.len(), 3);
        assert_ne!(report.coefficients[0], Real::zero());
        assert_eq!(report.coefficients[1], Real::zero());
        assert_eq!(
            real(2) * report.coefficients[0].clone() + report.coefficients[2].clone(),
            Real::zero()
        );
    }
}

/// Project y - 2^40 α at α² = 2. A coefficient denial belongs to the visible
/// projection status and a larger scope must recover y² - 2^81.
#[test]
fn quotient_fiber_reports_nested_coefficient_denial() {
    use crate::work_budget::{WorkKind, with_coefficient_bit_limit};
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        let root = represented_root(vec![real(-2), real(0), real(1)], real(1), real(2), policy);
        let polynomial =
            BivariatePolynomial::new(vec![vec![real(0), real(1)], vec![real(-(1_i64 << 40))]]);
        let run = || {
            project_bivariate_fiber_at_algebraic_parameter(
                &polynomial,
                CurveResultantParameter::First,
                &root,
                8,
            )
        };
        let denied = with_coefficient_bit_limit(24, || {
            let report = run();
            assert_eq!(
                report.status,
                AlgebraicFiberProjectionStatus::BudgetExhausted
            );
            assert!(report.coefficients.is_empty());
        });
        assert_eq!(
            denied.result.unwrap_err().kind(),
            WorkKind::CoefficientGrowth
        );
        let retry = with_coefficient_bit_limit(128, run).result.unwrap();
        assert_eq!(retry.status, AlgebraicFiberProjectionStatus::Constructed);
        assert_eq!(
            retry.coefficients,
            [-real(2).powi_i64(81).unwrap(), real(0), real(1)]
        );
    }
}

/// Transpose the diagonal over irreducible and reducible carriers and compare projections. Replay
/// malformed selectors through both field admission and projection.
#[test]
fn quotient_ring_fiber_projection_shares_local_field_admission_in_both_orientations() {
    let retained_first =
        BivariatePolynomial::new(vec![vec![Real::zero(), Real::one()], vec![real(-1)]]);
    let retained_second =
        BivariatePolynomial::new(vec![vec![Real::zero(), real(-1)], vec![Real::one()]]);

    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        for defining_polynomial in [
            vec![real(-1), Real::zero(), real(2)],
            vec![real(2), real(-1), real(-4), real(2)],
        ] {
            let retained_root =
                represented_root(defining_polynomial, rational(2, 3), rational(3, 4), policy);
            let first = project_bivariate_fiber_at_algebraic_parameter(
                &retained_first,
                CurveResultantParameter::First,
                &retained_root,
                8,
            );
            let second = project_bivariate_fiber_at_algebraic_parameter(
                &retained_second,
                CurveResultantParameter::Second,
                &retained_root,
                8,
            );
            assert_eq!(first.status, AlgebraicFiberProjectionStatus::Constructed);
            assert_eq!(second, first);
        }
    }

    let valid = represented_root(
        vec![real(-1), Real::zero(), real(2)],
        rational(2, 3),
        rational(3, 4),
        PredicatePolicy::STRICT,
    );
    let mut invalid_validation = valid.clone();
    invalid_validation.validation.status = AlgebraicRootValidationStatus::InvalidPolynomial;
    let mut nonunit = valid.clone();
    nonunit.interval.distinct_root_count = 2;
    let mut constant = valid;
    constant.polynomial_coefficients = vec![Real::one()];
    for invalid in [invalid_validation, nonunit, constant] {
        assert!(matches!(
            replay_local_algebraic_field_selection(&invalid),
            Err(LocalFieldError::InvalidEvidence)
        ));
        assert!(LocalAlgebraicField::new(&invalid, PredicatePolicy::STRICT).is_err());
        let report = project_bivariate_fiber_at_algebraic_parameter(
            &retained_first,
            CurveResultantParameter::First,
            &invalid,
            8,
        );
        assert_eq!(
            report.status,
            AlgebraicFiberProjectionStatus::InvalidEvidence
        );
        assert!(report.coefficients.is_empty());
    }
}

/// Refuse limits below the degree-ten base and verify the full norm polynomial at the exact
/// limit.
#[test]
fn quotient_ring_fiber_projection_obeys_an_explicit_degree_budget() {
    // For 2 alpha^10 - 1 = 0 and F(alpha, y) = y - alpha, the norm is a
    // nonzero scalar multiple of 2 y^10 - 1. Smaller explicit budgets must
    // reject the field before constructing the exact 2^10-state determinant.
    let polynomial = BivariatePolynomial::new(vec![vec![real(0), real(1)], vec![real(-1)]]);
    let mut defining_polynomial = vec![Real::zero(); 11];
    defining_polynomial[0] = real(-1);
    defining_polynomial[10] = real(2);
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        let alpha = represented_root(
            defining_polynomial.clone(),
            rational(9, 10),
            Real::one(),
            policy,
        );
        for max_degree in [0, 1, 8, 9] {
            let bounded = project_bivariate_fiber_at_algebraic_parameter(
                &polynomial,
                CurveResultantParameter::First,
                &alpha,
                max_degree,
            );
            assert_eq!(
                bounded.status,
                AlgebraicFiberProjectionStatus::DegreeLimitExceeded {
                    degree: 10,
                    limit: max_degree
                }
            );
            assert!(bounded.coefficients.is_empty());
        }

        let projected = project_bivariate_fiber_at_algebraic_parameter(
            &polynomial,
            CurveResultantParameter::First,
            &alpha,
            10,
        );
        assert_eq!(
            projected.status,
            AlgebraicFiberProjectionStatus::Constructed
        );
        assert_eq!(projected.coefficients.len(), 11);
        assert!(matches!(
            compare_reals(
                &projected.coefficients[10],
                &Real::zero(),
                PredicatePolicy::STRICT
            )
            .value(),
            Some(Ordering::Less | Ordering::Greater)
        ));
        assert!(
            projected.coefficients[1..10]
                .iter()
                .all(|coefficient| coefficient == &Real::zero())
        );
        assert_eq!(
            real(2) * projected.coefficients[0].clone() + projected.coefficients[10].clone(),
            Real::zero()
        );
    }
}

/// Isolate a repeated rational midpoint and a simple irrational root with zero Sturm rows over a
/// quadratic base.
#[test]
fn selected_algebraic_fiber_isolation_uses_division_free_bernstein_path() {
    // For alpha=sqrt(1/2), isolate (y-alpha)(y-1/2)^2. The rational
    // midpoint is deflated exactly and the remaining selected-field root
    // stays algebraic without constructing a primitive element.
    let polynomial = BivariatePolynomial::new(vec![
        vec![Real::zero(), rational(1, 4), real(-1), Real::one()],
        vec![rational(-1, 4), Real::one(), real(-1)],
    ]);
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        let alpha = represented_root(
            vec![real(-1), Real::zero(), real(2)],
            rational(2, 3),
            rational(3, 4),
            policy,
        );
        let report = isolate_bivariate_fiber_roots_at_algebraic_parameter(
            &polynomial,
            CurveResultantParameter::First,
            &alpha,
            &Real::zero(),
            &Real::one(),
            AlgebraicFiberRootIsolationConfig {
                max_subdivision_depth: 64,
                refinement_steps: 4,
            },
            policy,
        );
        assert_eq!(report.status, AlgebraicFiberRootIsolationStatus::Isolated);
        assert_eq!(report.intervals.len(), 2);
        assert_eq!(report.intervals[0].exact_root, Some(rational(1, 2)));
        assert!(report.intervals[1].exact_root.is_none());
        assert_eq!(report.intervals[1].distinct_root_count, 1);
        assert_eq!(report.sturm_sequence_length, 0);
        assert!(report.subdivision_steps > 0);
    }
}

/// Isolate an irrational double root by falling back to Sturm after exhausting the bounded
/// Bernstein attempt.
#[test]
fn selected_algebraic_fiber_isolation_falls_back_for_repeated_irrational_root() {
    // At alpha=sqrt(1/2), y^2-2 alpha y+1/2=(y-alpha)^2. Its
    // Bernstein variation remains two around the irrational double root,
    // so a bounded Bernstein attempt must retain the exact Sturm fallback.
    let polynomial = BivariatePolynomial::new(vec![
        vec![rational(1, 2), Real::zero(), Real::one()],
        vec![Real::zero(), real(-2)],
    ]);
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        let alpha = represented_root(
            vec![real(-1), Real::zero(), real(2)],
            rational(2, 3),
            rational(3, 4),
            policy,
        );
        let report = isolate_bivariate_fiber_roots_at_algebraic_parameter(
            &polynomial,
            CurveResultantParameter::First,
            &alpha,
            &Real::zero(),
            &Real::one(),
            AlgebraicFiberRootIsolationConfig {
                max_subdivision_depth: 4,
                refinement_steps: 0,
            },
            policy,
        );
        assert_eq!(report.status, AlgebraicFiberRootIsolationStatus::Isolated);
        assert_eq!(report.intervals.len(), 1);
        assert!(report.intervals[0].exact_root.is_none());
        assert_eq!(report.intervals[0].distinct_root_count, 1);
        assert!(report.sturm_sequence_length > 1);
    }
}

/// Use a deflated rational midpoint as a boundary during the Sturm restart so that the remaining
/// irrational isolator excludes that midpoint.
#[test]
fn selected_fiber_fallback_partitions_at_a_deflated_rational_root() {
    // At alpha=sqrt(1/2), this is (y-1/2)(y-alpha)^2. Bernstein discovers
    // the rational root but cannot finish the irrational double root, so
    // the Sturm restart must use 1/2 as a boundary. No isolator for alpha
    // may straddle the other root after that root has been deflated.
    let polynomial = BivariatePolynomial::new(vec![
        vec![
            rational(-1, 4),
            rational(1, 2),
            rational(-1, 2),
            Real::one(),
        ],
        vec![Real::zero(), Real::one(), real(-2)],
    ]);
    let half = rational(1, 2);
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        let alpha = represented_root(
            vec![real(-1), Real::zero(), real(2)],
            rational(2, 3),
            rational(3, 4),
            policy,
        );
        let report = isolate_bivariate_fiber_roots_at_algebraic_parameter(
            &polynomial,
            CurveResultantParameter::First,
            &alpha,
            &Real::zero(),
            &Real::one(),
            AlgebraicFiberRootIsolationConfig {
                max_subdivision_depth: 4,
                refinement_steps: 0,
            },
            policy,
        );
        assert_eq!(report.status, AlgebraicFiberRootIsolationStatus::Isolated);
        assert_eq!(report.intervals.len(), 2);
        assert!(
            report
                .intervals
                .iter()
                .any(|interval| interval.exact_root.as_ref() == Some(&half))
        );
        let algebraic = report
            .intervals
            .iter()
            .find(|interval| interval.exact_root.is_none())
            .expect("irrational double-root isolator");
        assert!(crate::test_support::real_order(&algebraic.lower, &half).is_ge());
        assert!(report.sturm_sequence_length > 1);
        assert!(report.subdivision_steps > 1);
    }
}

/// Recover three rational points and an irrational double root together, replay their isolators
/// and check exact certainty.
#[test]
fn selected_fiber_repeated_and_rational_roots_complete() {
    // At alpha=sqrt(1/2), combine its repeated root with rational roots
    // 1/4, 1/2, and 3/4. The Sturm coefficients include small nonzero
    // values which exceed the hot local-field signing schedule. Their
    // exact nonzero certificates must permit refinement to completion.
    let q = vec![
        rational(-3, 32),
        rational(11, 16),
        rational(-3, 2),
        Real::one(),
    ];
    let retained_first_coefficients = vec![
        {
            let mut row = vec![Real::zero(), Real::zero()];
            row.extend(q.iter().cloned());
            row
        },
        {
            let mut row = vec![Real::zero()];
            row.extend(q.iter().map(|coefficient| coefficient * real(-2)));
            row
        },
        q,
    ];
    let retained_second_coefficients = (0..retained_first_coefficients[0].len())
        .map(|power| {
            retained_first_coefficients
                .iter()
                .map(|row| row.get(power).cloned().unwrap_or_else(Real::zero))
                .collect()
        })
        .collect();
    let retained_first = BivariatePolynomial::new(retained_first_coefficients);
    let retained_second = BivariatePolynomial::new(retained_second_coefficients);

    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        for defining_polynomial in [
            vec![real(-1), Real::zero(), real(2)],
            vec![real(2), real(-1), real(-4), real(2)],
        ] {
            let alpha =
                represented_root(defining_polynomial, rational(2, 3), rational(3, 4), policy);
            for (polynomial, retained_parameter) in [
                (&retained_first, CurveResultantParameter::First),
                (&retained_second, CurveResultantParameter::Second),
            ] {
                let report = isolate_bivariate_fiber_roots_at_algebraic_parameter(
                    polynomial,
                    retained_parameter,
                    &alpha,
                    &Real::zero(),
                    &Real::one(),
                    AlgebraicFiberRootIsolationConfig {
                        max_subdivision_depth: 16,
                        refinement_steps: 0,
                    },
                    policy,
                );
                assert_eq!(report.status, AlgebraicFiberRootIsolationStatus::Isolated);
                assert_eq!(report.intervals.len(), 4);
                // The traversal must retain the order after each deflation,
                // including the two rational cuts around the double root.
                for pair in report.intervals.windows(2) {
                    assert!(
                        crate::test_support::real_order(&pair[0].upper, &pair[1].lower).is_le()
                    );
                }
                for root in &report.intervals {
                    if let Some(value) = &root.exact_root {
                        assert_eq!(&root.lower, value);
                        assert_eq!(&root.upper, value);
                        assert!([rational(1, 4), rational(1, 2), rational(3, 4)].contains(value));
                        continue;
                    }
                    let replay = count_bivariate_fiber_roots_at_algebraic_parameter_closed(
                        polynomial,
                        retained_parameter,
                        &alpha,
                        &root.lower,
                        &root.upper,
                        policy,
                    );
                    assert_eq!(replay.status, AlgebraicFiberRootCountStatus::Counted);
                    assert_eq!(replay.distinct_root_count, Some(1));
                }
                for value in [rational(1, 4), rational(1, 2), rational(3, 4)] {
                    assert!(report.intervals.iter().any(|root| {
                        root.exact_root.as_ref() == Some(&value)
                            || crate::test_support::real_order(&root.lower, &value).is_lt()
                                && crate::test_support::real_order(&value, &root.upper).is_lt()
                    }));
                }
                let irrational = &report.intervals[2];
                assert!(
                    crate::test_support::real_order(&irrational.lower, &rational(1, 2)).is_ge()
                );
                assert!(
                    crate::test_support::real_order(&irrational.upper, &rational(3, 4)).is_le()
                );
                assert_eq!(irrational.distinct_root_count, 1);
                assert!(report.sturm_sequence_length > 1);
                assert!(report.subdivision_steps > 0);
                assert!(report.retained_refinement_steps > 0);
                assert_eq!(report.certainty, Certainty::Exact);
            }
        }
    }
}

/// Count a cubic's distinct roots at its double-root parameter and at a simple-root
/// specialization under signed scaling.
#[test]
fn rational_sturm_preserves_selected_multiplicity_and_negative_scales() {
    // F(t,u)=u^3+t*u+1 has two distinct roots at
    // t=-cbrt(27/4): beta=cbrt(1/2) is double and -2*beta is simple.
    // The same reducible defining polynomial also owns t=5, where F is
    // strictly increasing and has exactly one real root.
    let defining = vec![real(-135), real(27), real(0), real(-20), real(4)];
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        for (lower, upper, count, length) in [(-2, -1, 2, 3), (4, 6, 1, 4)] {
            let root = represented_root(defining.clone(), real(lower), real(upper), policy);
            for scale in [Real::one(), rational(-3, 7)] {
                let fiber = BivariatePolynomial::new(vec![
                    vec![scale.clone(), real(0), real(0), scale.clone()],
                    vec![real(0), scale],
                ]);
                let mut field = LocalAlgebraicField::new(&root, policy).unwrap();
                let local =
                    local_fiber_polynomial(&fiber, CurveResultantParameter::First, &mut field)
                        .unwrap();
                let derivative = derivative_local_polynomial(&local, &field).unwrap();
                assert!(
                    rational_local_subresultant_rows(&local, &derivative, &mut field)
                        .unwrap()
                        .is_some()
                );
                let report = count_bivariate_fiber_roots_at_algebraic_parameter(
                    &fiber,
                    CurveResultantParameter::First,
                    &root,
                    &real(-3),
                    &real(3),
                    policy,
                );
                assert_eq!(report.status, AlgebraicFiberRootCountStatus::Counted);
                assert_eq!(report.distinct_root_count, Some(count));
                assert_eq!(report.sturm_sequence_length, length);
                assert_eq!(report.certainty, Certainty::Exact);
            }
        }
    }
}

/// Count roots when a specialized remainder loses degree and when the input carries exact radical
/// coefficients.
#[test]
fn rational_sturm_preserves_degree_changes_and_general_exact_coefficients() {
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        let sqrt_three = real(3).sqrt().unwrap();
        let cases = [
            // F=u^4+u+t has one critical point. F(0)<0 and F(+/-2)>0
            // at t=-sqrt(2), so there are exactly two real roots.
            (
                vec![real(-2), real(0), real(1)],
                real(-2),
                real(-1),
                BivariatePolynomial::new(vec![
                    vec![real(0), real(1), real(0), real(0), real(1)],
                    vec![real(1)],
                ]),
                2,
            ),
            // At t=sqrt(3), the linear PRS row loses only its leading
            // term. F=u*(u^2+t*u+1) has only the simple root zero.
            (
                vec![real(-3), real(0), real(1)],
                real(1),
                real(2),
                BivariatePolynomial::new(vec![
                    vec![real(0), real(1), real(0), real(1)],
                    vec![real(0), real(0), real(1)],
                ]),
                1,
            ),
            // Arbitrary exact Real coefficients remain on their exact
            // field path: (u-sqrt(3))*(u+1) has two represented roots.
            (
                vec![real(-2), real(0), real(1)],
                real(1),
                real(2),
                BivariatePolynomial::new(vec![vec![
                    -sqrt_three.clone(),
                    Real::one() - &sqrt_three,
                    Real::one(),
                ]]),
                2,
            ),
        ];
        for (defining, lower, upper, fiber, count) in cases {
            let root = represented_root(defining, lower, upper, policy);
            let report = count_bivariate_fiber_roots_at_algebraic_parameter(
                &fiber,
                CurveResultantParameter::First,
                &root,
                &real(-2),
                &real(2),
                policy,
            );
            assert_eq!(report.status, AlgebraicFiberRootCountStatus::Counted);
            assert_eq!(report.distinct_root_count, Some(count));
            assert_eq!(report.certainty, Certainty::Exact);
        }
    }
}

/// Replay the sign of a retained degree-41 contact coefficient and its negation, checking reuse
/// of the refined endpoint.
#[test]
fn certified_nonzero_signs_share_the_refined_degree_41_endpoint() {
    // Boolean normalization compares a selected circle contact with its
    // ordinary algebraic endpoint. Its linear common factor leaves this
    // nonzero coefficient over the retained degree-41 presentation.
    let source: serde_json::Value = serde_json::from_str(include_str!(
        "../../tests/data/nonph_fillet_circle_contact.json"
    ))
    .unwrap();
    let data: serde_json::Value = serde_json::from_str(include_str!(
        "../../tests/data/nonph_fillet_endpoint_sign.json"
    ))
    .unwrap();
    let read = |value: &serde_json::Value| {
        Real::new(
            value
                .as_str()
                .unwrap()
                .parse::<hyperreal::Rational>()
                .unwrap(),
        )
    };
    let predicate = data["predicate"]
        .as_array()
        .unwrap()
        .iter()
        .map(&read)
        .collect::<Vec<_>>();
    let opposite = predicate.iter().map(|value| -value).collect::<Vec<_>>();
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        let root = represented_root(
            source["base"]
                .as_array()
                .unwrap()
                .iter()
                .map(&read)
                .collect(),
            read(&data["interval"][0]),
            read(&data["interval"][1]),
            policy,
        );
        let mut field = LocalAlgebraicField::new(&root, policy).unwrap();
        assert_eq!(field.sign_polynomial(&predicate).unwrap(), Ordering::Less);
        let refinements = field.refinement_steps;
        // A related query uses the same certified singleton instead of
        // rebuilding a second sign proof over the same broad interval.
        assert_eq!(field.sign_polynomial(&opposite).unwrap(), Ordering::Greater);
        assert_eq!(field.refinement_steps, refinements);
        assert_eq!(field.certainty, Certainty::Exact);
    }
}

/// Distinguish a vanishing polynomial from its perturbations by ±2⁻¹⁹² at both quadratic
/// conjugates and check refinement reuse.
#[test]
fn certified_nonzero_signs_distinguish_small_values_from_selected_zeros() {
    let epsilon = (Real::one()
        / Real::new(hyperreal::Rational::from_bigint(
            num::BigInt::from(1) << 192_usize,
        )))
    .unwrap();
    let zero = vec![real(-2), real(0), real(1)];
    let positive = vec![real(-2) + &epsilon, real(0), real(1)];
    let negative = positive.iter().map(|value| -value).collect::<Vec<_>>();
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        for (lower, upper) in [(-2, -1), (1, 2)] {
            // Both selected conjugates have Q(alpha)=2^-192, despite
            // the foreign factor t-3 in their defining polynomial.
            let root = represented_root(
                vec![real(6), real(-2), real(-3), real(1)],
                real(lower),
                real(upper),
                policy,
            );
            let mut field = LocalAlgebraicField::new(&root, policy).unwrap();
            assert_eq!(field.sign_polynomial(&zero).unwrap(), Ordering::Equal);
            assert_eq!(field.sign_polynomial(&positive).unwrap(), Ordering::Greater);
            let refinements = field.refinement_steps;
            assert_eq!(field.sign_polynomial(&negative).unwrap(), Ordering::Less);
            assert_eq!(field.refinement_steps, refinements);
            assert_eq!(field.certainty, Certainty::Exact);
        }
    }
}

/// Replay the archived fillet contact and certify a single distinct repeated root in both
/// parameter orientations.
#[test]
fn rational_subresultants_replay_degree_41_fillet_contact_in_both_orientations() {
    // A radius-2/5 fillet between two non-PH quadratic Beziers, followed
    // by Boolean normalization, retains this exact circle/curve fiber.
    // Its one contact in [0,1] is repeated; the defining polynomial also
    // contains degree-2 and degree-5 factors outside its selected isolator.
    let data: serde_json::Value = serde_json::from_str(include_str!(
        "../../tests/data/nonph_fillet_circle_contact.json"
    ))
    .unwrap();
    let read = |value: &serde_json::Value| {
        Real::new(
            value
                .as_str()
                .unwrap()
                .parse::<hyperreal::Rational>()
                .unwrap(),
        )
    };
    let polynomial = |key: &str, transposed: bool| {
        let coefficients = data[key]
            .as_array()
            .unwrap()
            .iter()
            .map(|row| {
                row.as_array()
                    .unwrap()
                    .iter()
                    .map(&read)
                    .collect::<Vec<_>>()
            })
            .collect::<Vec<_>>();
        if !transposed {
            return BivariatePolynomial::new(coefficients);
        }
        let mut swapped = vec![
            vec![Real::zero(); coefficients.len()];
            coefficients.iter().map(Vec::len).max().unwrap()
        ];
        for (i, row) in coefficients.iter().enumerate() {
            for (j, value) in row.iter().enumerate() {
                swapped[j][i] = value.clone();
            }
        }
        BivariatePolynomial::new(swapped)
    };
    let fibers = [
        (
            polynomial("incidence", false),
            polynomial("predicate", false),
            CurveResultantParameter::First,
        ),
        (
            polynomial("incidence", true),
            polynomial("predicate", true),
            CurveResultantParameter::Second,
        ),
    ];
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        let root = represented_root(
            data["base"].as_array().unwrap().iter().map(&read).collect(),
            read(&data["base_interval"][0]),
            read(&data["base_interval"][1]),
            policy,
        );
        for (fiber, predicate, orientation) in &fibers {
            let report = isolate_bivariate_fiber_roots_at_algebraic_parameter(
                fiber,
                *orientation,
                &root,
                &Real::zero(),
                &Real::one(),
                AlgebraicFiberRootIsolationConfig {
                    max_subdivision_depth: 512,
                    refinement_steps: 8,
                },
                policy,
            );
            assert_eq!(report.status, AlgebraicFiberRootIsolationStatus::Isolated);
            assert_eq!(report.intervals.len(), 1);
            assert_eq!(report.intervals[0].distinct_root_count, 1);
            assert!(
                crate::test_support::real_order(&report.intervals[0].lower, &Real::zero()).is_ge()
            );
            assert!(
                crate::test_support::real_order(&report.intervals[0].upper, &Real::one()).is_le()
            );
            assert_eq!(report.sturm_sequence_length, 8);
            assert_eq!(report.certainty, Certainty::Exact);
            // Incidence and the branch predicate share one root in this
            // isolator. Their degrees differ by two; forcing monic local
            // remainders used to expand expensive algebraic inverses.
            for (first, second) in [(fiber, predicate), (predicate, fiber)] {
                let common = count_bivariate_common_fiber_roots_at_algebraic_parameter(
                    first,
                    second,
                    *orientation,
                    &root,
                    &read(&data["common_root_interval"][0]),
                    &read(&data["common_root_interval"][1]),
                    policy,
                );
                assert_eq!(common.status, AlgebraicFiberRootCountStatus::Counted);
                assert_eq!(common.distinct_root_count, Some(1));
                assert_eq!(common.certainty, Certainty::Exact);
            }
        }
    }
}

/// Count the known shared roots of polynomials with coprime cofactors through degree gaps in the
/// remainder sequence.
#[test]
fn rational_subresultants_preserve_common_roots_across_degree_gaps() {
    // Both pairs have coprime rational cofactors. Their common factor is
    // (u^2-t)^multiplicity. The second pair has equal initial degrees and
    // an abnormal 5 -> 3 (or 7 -> 5) drop inside the PRS.
    let pairs = [
        (vec![1, 0, 2, 0, 0, 1], vec![1, 0, 0, 1]),
        (vec![1, 1, 0, 1], vec![1, 0, 0, 1]),
    ];
    let polynomial = |factor: &[i64], multiplicity, scale: Real| {
        let factor = factor
            .iter()
            .map(|&value| real(value) * &scale)
            .collect::<Vec<_>>();
        let shift = |places, values: Vec<Real>| {
            let mut row = vec![Real::zero(); places];
            row.extend(values);
            row
        };
        BivariatePolynomial::new(if multiplicity == 1 {
            vec![
                shift(2, factor.clone()),
                factor.iter().map(|value| -value).collect(),
            ]
        } else {
            vec![
                shift(4, factor.clone()),
                shift(2, factor.iter().map(|value| real(-2) * value).collect()),
                factor,
            ]
        })
    };
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        for (lower, upper, count) in [(-2, -1, 0), (1, 2, 2)] {
            // (t^2-2)*(t-3) keeps a foreign factor in the presentation.
            let root = represented_root(
                vec![real(6), real(-2), real(-3), real(1)],
                real(lower),
                real(upper),
                policy,
            );
            for multiplicity in [1, 2] {
                for (a, b) in &pairs {
                    let first = polynomial(a, multiplicity, rational(2, 7));
                    let second = polynomial(b, multiplicity, rational(-3, 5));
                    for (first, second) in [(&first, &second), (&second, &first)] {
                        let report = count_bivariate_common_fiber_roots_at_algebraic_parameter(
                            first,
                            second,
                            CurveResultantParameter::First,
                            &root,
                            &real(-2),
                            &real(2),
                            policy,
                        );
                        assert_eq!(report.status, AlgebraicFiberRootCountStatus::Counted);
                        assert_eq!(report.distinct_root_count, Some(count));
                        assert_eq!(report.certainty, Certainty::Exact);
                    }
                }
            }
        }
    }
}

/// Check common-root counts after a specialized remainder loses degree, including a common root
/// represented by an exact radical.
#[test]
fn rational_subresultants_preserve_selected_degree_changes_and_exact_coefficients() {
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        let root = represented_root(vec![real(-3), real(0), real(1)], real(1), real(2), policy);
        let sqrt_three = real(3).sqrt().unwrap();
        let cases = [
            // F=u^3+t*u^2+u, G=dF/du. At sqrt(3) the linear PRS row
            // loses degree but remains nonzero; the inputs are coprime.
            (
                BivariatePolynomial::new(vec![
                    vec![real(0), real(1), real(0), real(1)],
                    vec![real(0), real(0), real(1)],
                ]),
                BivariatePolynomial::new(vec![
                    vec![real(1), real(0), real(3)],
                    vec![real(0), real(2)],
                ]),
                0,
            ),
            // The common root sqrt(3) uses general exact Real payloads.
            (
                BivariatePolynomial::new(vec![vec![
                    -sqrt_three.clone(),
                    Real::one() - &sqrt_three,
                    Real::one(),
                ]]),
                BivariatePolynomial::new(vec![vec![
                    real(2) * &sqrt_three,
                    -real(2) - &sqrt_three,
                    Real::one(),
                ]]),
                1,
            ),
        ];
        for (first, second, count) in cases {
            let mut field = LocalAlgebraicField::new(&root, policy).unwrap();
            let local_first =
                local_fiber_polynomial(&first, CurveResultantParameter::First, &mut field).unwrap();
            let local_second =
                local_fiber_polynomial(&second, CurveResultantParameter::First, &mut field)
                    .unwrap();
            assert!(
                rational_local_subresultant_rows(&local_first, &local_second, &mut field)
                    .unwrap()
                    .is_none()
            );
            let report = count_bivariate_common_fiber_roots_at_algebraic_parameter(
                &first,
                &second,
                CurveResultantParameter::First,
                &root,
                &real(-3),
                &real(3),
                policy,
            );
            assert_eq!(report.status, AlgebraicFiberRootCountStatus::Counted);
            assert_eq!(report.distinct_root_count, Some(count));
            assert_eq!(report.certainty, Certainty::Exact);
        }
    }
}

/// Count a repeated contact between the selected cube roots of 1/2 and 1/4 on either axis and
/// check a disjoint interval.
#[test]
fn local_field_sturm_counts_even_multiplicity_in_both_orientations() {
    // alpha = cbrt(1/2), beta = alpha^2 = cbrt(1/4).
    let relation = BivariatePolynomial::new(vec![
        vec![real(0), real(0), real(1)],
        vec![],
        vec![real(0), real(-2)],
        vec![],
        vec![real(1)],
    ]);
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        let alpha = represented_root(
            vec![real(-1), real(0), real(0), real(2)],
            rational(3, 4),
            rational(4, 5),
            policy,
        );
        let beta = represented_root(
            vec![real(-1), real(0), real(0), real(4)],
            rational(3, 5),
            rational(2, 3),
            policy,
        );

        let retained_first = count_bivariate_fiber_roots_at_algebraic_parameter(
            &relation,
            CurveResultantParameter::First,
            &alpha,
            &beta.interval.lower,
            &beta.interval.upper,
            policy,
        );
        assert_eq!(
            retained_first.status,
            AlgebraicFiberRootCountStatus::Counted
        );
        assert_eq!(retained_first.distinct_root_count, Some(1));
        assert_eq!(retained_first.certainty, Certainty::Exact);

        let retained_second = count_bivariate_fiber_roots_at_algebraic_parameter(
            &relation,
            CurveResultantParameter::Second,
            &beta,
            &alpha.interval.lower,
            &alpha.interval.upper,
            policy,
        );
        assert_eq!(
            retained_second.status,
            AlgebraicFiberRootCountStatus::Counted
        );
        assert_eq!(retained_second.distinct_root_count, Some(1));
        assert_eq!(retained_second.certainty, Certainty::Exact);

        let empty_interval = count_bivariate_fiber_roots_at_algebraic_parameter(
            &relation,
            CurveResultantParameter::First,
            &alpha,
            &real(0),
            &rational(1, 2),
            policy,
        );
        assert_eq!(
            empty_interval.status,
            AlgebraicFiberRootCountStatus::Counted
        );
        assert_eq!(empty_interval.distinct_root_count, Some(0));
    }
}

/// Check the benchmark's eight unsorted, overlapping intervals and a reversed
/// interval in one batch. Cubing the positive endpoints gives each expected
/// count independently of both the single and batched implementations.
#[test]
fn local_field_sturm_batches_candidate_intervals_without_changing_reports() {
    // At alpha = cbrt(1/2), this relation specializes to
    // (beta-alpha^2)^2. The sole distinct beta root is cbrt(1/4).
    let relation = BivariatePolynomial::new(vec![
        vec![real(0), real(0), real(1)],
        vec![],
        vec![real(0), real(-2)],
        vec![],
        vec![real(1)],
    ]);
    let zero = real(0);
    let half = rational(1, 2);
    let three_fifths = rational(3, 5);
    let two_thirds = rational(2, 3);
    let one = real(1);
    let reversed_lower = rational(4, 5);
    let reversed_upper = rational(3, 4);
    let intervals = [
        (&zero, &half),
        (&three_fifths, &two_thirds),
        (&two_thirds, &one),
        (&reversed_lower, &reversed_upper),
        (&rational(1, 10), &rational(11, 20)),
        (&rational(31, 50), &rational(13, 20)),
        (&rational(7, 10), &rational(9, 10)),
        (&rational(29, 50), &rational(33, 50)),
        (&rational(1, 4), &rational(3, 4)),
    ];
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        let alpha = represented_root(
            vec![real(-1), real(0), real(0), real(2)],
            rational(3, 4),
            rational(4, 5),
            policy,
        );
        let batched = count_bivariate_fiber_roots_at_algebraic_parameter_intervals(
            &relation,
            CurveResultantParameter::First,
            &alpha,
            &intervals,
            policy,
        )
        .expect("reserve fiber count batch");
        assert_eq!(batched.len(), intervals.len());
        for ((lower, upper), batch_report) in intervals.iter().zip(&batched) {
            let independent = count_bivariate_fiber_roots_at_algebraic_parameter(
                &relation,
                CurveResultantParameter::First,
                &alpha,
                lower,
                upper,
                policy,
            );
            assert_eq!(batch_report.status, independent.status);
            assert_eq!(
                batch_report.distinct_root_count,
                independent.distinct_root_count
            );
            if batch_report.status != AlgebraicFiberRootCountStatus::InvalidInterval {
                assert_eq!(
                    batch_report.sturm_sequence_length,
                    independent.sturm_sequence_length
                );
            }
            assert_eq!(batch_report.certainty, independent.certainty);
        }
        for (index, count) in [
            (0, 0),
            (1, 1),
            (2, 0),
            (4, 0),
            (5, 1),
            (6, 0),
            (7, 1),
            (8, 1),
        ] {
            let report = &batched[index];
            assert_eq!(report.status, AlgebraicFiberRootCountStatus::Counted);
            assert_ne!(report.certainty, Certainty::Approximate);
            assert_eq!(report.distinct_root_count, Some(count), "interval {index}");
        }
        assert_eq!(batched[3].distinct_root_count, None);
        assert_eq!(
            batched[3].status,
            AlgebraicFiberRootCountStatus::InvalidInterval
        );
    }
}

/// Require one endpoint-root report per interval for a double root on either boundary, on both
/// axes and with two base presentations.
#[test]
fn local_field_sturm_batches_preserve_endpoint_reports_in_both_orientations() {
    let retained_first = BivariatePolynomial::new(vec![vec![real(1), real(-2), real(1)]]);
    let retained_second =
        BivariatePolynomial::new(vec![vec![real(1)], vec![real(-2)], vec![real(1)]]);
    let zero = real(0);
    let one = real(1);
    let two = real(2);
    let three = real(3);
    let intervals = [(&one, &two), (&one, &three), (&zero, &one)];

    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        for defining_polynomial in [
            vec![real(-2), real(0), real(1)],
            vec![real(6), real(-2), real(-3), real(1)],
        ] {
            let retained_root = represented_root(defining_polynomial, real(1), real(2), policy);
            for (relation, retained_parameter) in [
                (&retained_first, CurveResultantParameter::First),
                (&retained_second, CurveResultantParameter::Second),
            ] {
                let batched = count_bivariate_fiber_roots_at_algebraic_parameter_intervals(
                    relation,
                    retained_parameter,
                    &retained_root,
                    &intervals,
                    policy,
                )
                .expect("reserve fiber count batch");
                assert_eq!(batched.len(), intervals.len());
                for ((lower, upper), batch_report) in intervals.iter().zip(&batched) {
                    let independent = count_bivariate_fiber_roots_at_algebraic_parameter(
                        relation,
                        retained_parameter,
                        &retained_root,
                        lower,
                        upper,
                        policy,
                    );
                    assert_eq!(batch_report, &independent);
                    assert_eq!(batch_report.certainty, Certainty::Exact);
                }
                assert!(batched.iter().all(|report| {
                    report.status == AlgebraicFiberRootCountStatus::EndpointRoot
                        && report.distinct_root_count.is_none()
                }));
            }
        }
    }
}

/// Recognize an identically vanishing specialization and leave its distinct-root count
/// unspecified.
#[test]
fn local_field_sturm_reports_an_identically_zero_specialization() {
    let policy = PredicatePolicy::STRICT;
    let alpha = represented_root(
        vec![real(-1), real(0), real(2)],
        rational(2, 3),
        rational(3, 4),
        policy,
    );
    let defining = BivariatePolynomial::new(vec![vec![real(-1)], vec![real(0)], vec![real(2)]]);
    let report = count_bivariate_fiber_roots_at_algebraic_parameter(
        &defining,
        CurveResultantParameter::First,
        &alpha,
        &real(0),
        &real(1),
        policy,
    );
    assert_eq!(
        report.status,
        AlgebraicFiberRootCountStatus::IdenticallyZeroFiber
    );
    assert_eq!(report.distinct_root_count, None);
}

/// Select √2 from a reducible cubic and check fiber and common-root counts over the selected
/// factor.
#[test]
fn local_field_sturm_handles_a_reducible_defining_polynomial() {
    // (a^2 - 2)(a - 3) defines sqrt(2) locally on (7/5, 3/2).
    // The quotient by the whole cubic is not a field, so this exercises
    // denominator signing and exact common-root zero detection at the
    // selected factor rather than assuming global irreducibility.
    let relation = BivariatePolynomial::new(vec![
        vec![real(0), real(0), real(1)],
        vec![real(0), real(-2)],
        vec![real(1)],
    ]);
    let repeated_two_root_fiber = BivariatePolynomial::new(vec![
        vec![real(0), real(0), real(0), real(0), real(1)],
        vec![real(0), real(0), real(-2)],
        vec![real(1)],
    ]);
    let common_first =
        BivariatePolynomial::new(vec![vec![real(0), real(0), real(1)], vec![real(-1)]]);
    let common_second = BivariatePolynomial::new(vec![
        vec![real(0), real(0), real(1), real(1)],
        vec![real(-1), real(-1)],
    ]);
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        let alpha = represented_root(
            vec![real(6), real(-2), real(-3), real(1)],
            rational(7, 5),
            rational(3, 2),
            policy,
        );
        for retained_parameter in [
            CurveResultantParameter::First,
            CurveResultantParameter::Second,
        ] {
            let report = count_bivariate_fiber_roots_at_algebraic_parameter(
                &relation,
                retained_parameter,
                &alpha,
                &real(1),
                &real(2),
                policy,
            );
            assert_eq!(report.status, AlgebraicFiberRootCountStatus::Counted);
            assert_eq!(report.distinct_root_count, Some(1));
            assert_eq!(report.certainty, Certainty::Exact);
        }

        let two_roots = count_bivariate_fiber_roots_at_algebraic_parameter(
            &repeated_two_root_fiber,
            CurveResultantParameter::First,
            &alpha,
            &real(-2),
            &real(2),
            policy,
        );
        assert_eq!(two_roots.status, AlgebraicFiberRootCountStatus::Counted);
        assert_eq!(two_roots.distinct_root_count, Some(2));
        assert_eq!(two_roots.certainty, Certainty::Exact);

        let common = count_bivariate_common_fiber_roots_at_algebraic_parameter(
            &common_first,
            &common_second,
            CurveResultantParameter::First,
            &alpha,
            &real(1),
            &rational(5, 4),
            policy,
        );
        assert_eq!(common.status, AlgebraicFiberRootCountStatus::Counted);
        assert_eq!(common.distinct_root_count, Some(1));
        assert_eq!(common.certainty, Certainty::Exact);
    }
}

/// Count common roots after both generic leading terms vanish at the selected base, using either
/// axis as the retained coordinate.
#[test]
fn local_field_gcd_handles_specialized_degree_drops_in_both_orientations() {
    // A=2*a^3-1 and B=4*b^3-1 vanish at alpha=cuberoot(1/2)
    // and beta=alpha^2=cuberoot(1/4). Both equations have generic degree
    // three in either fiber, but their A*B leading terms disappear at the
    // selected retained root. The specialized GCD is b-a^2 (or b-a^2 as
    // a polynomial in a), so generic-degree subresultants are unnecessary.
    let first = BivariatePolynomial::new(vec![
        vec![real(1), real(1), real(0), real(-4)],
        vec![],
        vec![real(-1)],
        vec![real(-2), real(0), real(0), real(8)],
    ]);
    let second = BivariatePolynomial::new(vec![
        vec![real(1), real(2), real(0), real(-4)],
        vec![],
        vec![real(-2)],
        vec![real(-2), real(0), real(0), real(8)],
    ]);
    let rootless_after_drop = BivariatePolynomial::new(vec![
        vec![real(1), real(0), real(-1)],
        vec![],
        vec![],
        vec![real(0), real(0), real(2)],
    ]);
    let beta_defining = BivariatePolynomial::new(vec![vec![real(-1), real(0), real(0), real(4)]]);
    let alpha_defining =
        BivariatePolynomial::new(vec![vec![real(-1)], vec![], vec![], vec![real(2)]]);
    let alpha_relation =
        BivariatePolynomial::new(vec![vec![real(0), real(1)], vec![], vec![real(-1)]]);

    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        let alpha = represented_root(
            vec![real(-1), real(0), real(0), real(2)],
            rational(3, 4),
            rational(4, 5),
            policy,
        );
        let beta = represented_root(
            vec![real(-1), real(0), real(0), real(4)],
            rational(3, 5),
            rational(2, 3),
            policy,
        );
        for (retained_parameter, retained_root, lower, upper) in [
            (
                CurveResultantParameter::First,
                &alpha,
                &beta.interval.lower,
                &beta.interval.upper,
            ),
            (
                CurveResultantParameter::Second,
                &beta,
                &alpha.interval.lower,
                &alpha.interval.upper,
            ),
        ] {
            let report = count_bivariate_common_fiber_roots_at_algebraic_parameter(
                &first,
                &second,
                retained_parameter,
                retained_root,
                lower,
                upper,
                policy,
            );
            assert_eq!(report.status, AlgebraicFiberRootCountStatus::Counted);
            assert_eq!(report.distinct_root_count, Some(1));
            assert_eq!(report.certainty, Certainty::Exact);
        }

        let rootless = count_bivariate_common_fiber_roots_at_algebraic_parameter(
            &rootless_after_drop,
            &beta_defining,
            CurveResultantParameter::First,
            &alpha,
            &beta.interval.lower,
            &beta.interval.upper,
            policy,
        );
        assert_eq!(rootless.status, AlgebraicFiberRootCountStatus::Counted);
        assert_eq!(rootless.distinct_root_count, Some(0));

        let one_zero_equation = count_bivariate_common_fiber_roots_at_algebraic_parameter(
            &alpha_defining,
            &alpha_relation,
            CurveResultantParameter::First,
            &alpha,
            &beta.interval.lower,
            &beta.interval.upper,
            policy,
        );
        assert_eq!(
            one_zero_equation.status,
            AlgebraicFiberRootCountStatus::Counted
        );
        assert_eq!(one_zero_equation.distinct_root_count, Some(1));

        let both_zero = count_bivariate_common_fiber_roots_at_algebraic_parameter(
            &alpha_defining,
            &alpha_defining,
            CurveResultantParameter::First,
            &alpha,
            &beta.interval.lower,
            &beta.interval.upper,
            policy,
        );
        assert_eq!(
            both_zero.status,
            AlgebraicFiberRootCountStatus::IdenticallyZeroFiber
        );
    }
}

/// Compare closed and endpoint-reporting counts at repeated and simple boundary roots. Check
/// reversed bounds, a π coefficient and invalid root evidence.
#[test]
fn local_field_sturm_reports_rational_endpoint_roots_and_input_boundaries() {
    let policy = PredicatePolicy::STRICT;
    let half = rational(1, 2);
    let alpha = represented_exact_root(half.clone(), policy);
    let relation = BivariatePolynomial::new(vec![
        vec![real(0), real(0), real(1)],
        vec![real(0), real(-2)],
        vec![real(1)],
    ]);

    let counted = count_bivariate_fiber_roots_at_algebraic_parameter(
        &relation,
        CurveResultantParameter::First,
        &alpha,
        &real(0),
        &real(1),
        policy,
    );
    assert_eq!(counted.status, AlgebraicFiberRootCountStatus::Counted);
    assert_eq!(counted.distinct_root_count, Some(1));

    let endpoint = count_bivariate_fiber_roots_at_algebraic_parameter(
        &relation,
        CurveResultantParameter::First,
        &alpha,
        &half,
        &real(1),
        policy,
    );
    assert_eq!(endpoint.status, AlgebraicFiberRootCountStatus::EndpointRoot);
    let repeated_endpoint_owned = count_bivariate_fiber_roots_at_algebraic_parameter_closed(
        &relation,
        CurveResultantParameter::First,
        &alpha,
        &half,
        &real(1),
        policy,
    );
    assert_eq!(
        repeated_endpoint_owned.status,
        AlgebraicFiberRootCountStatus::Counted
    );
    assert_eq!(repeated_endpoint_owned.distinct_root_count, Some(1));

    // b(b-a)(b-1) has three distinct roots at a=1/2. The closed
    // contract owns rational roots at either bound and counts each once.
    let endpoint_owned_relation = BivariatePolynomial::new(vec![
        vec![real(0), real(0), real(-1), real(1)],
        vec![real(0), real(1), real(-1)],
    ]);
    let lower_closed = count_bivariate_fiber_roots_at_algebraic_parameter_closed(
        &endpoint_owned_relation,
        CurveResultantParameter::First,
        &alpha,
        &real(0),
        &rational(3, 4),
        policy,
    );
    assert_eq!(lower_closed.status, AlgebraicFiberRootCountStatus::Counted);
    assert_eq!(lower_closed.distinct_root_count, Some(2));
    let both_closed = count_bivariate_fiber_roots_at_algebraic_parameter_closed(
        &endpoint_owned_relation,
        CurveResultantParameter::First,
        &alpha,
        &real(0),
        &real(1),
        policy,
    );
    assert_eq!(both_closed.status, AlgebraicFiberRootCountStatus::Counted);
    assert_eq!(both_closed.distinct_root_count, Some(3));

    let reversed = count_bivariate_fiber_roots_at_algebraic_parameter(
        &relation,
        CurveResultantParameter::First,
        &alpha,
        &real(1),
        &real(0),
        policy,
    );
    assert_eq!(
        reversed.status,
        AlgebraicFiberRootCountStatus::InvalidInterval
    );

    let real_coefficient = count_bivariate_fiber_roots_at_algebraic_parameter(
        &BivariatePolynomial::new(vec![vec![Real::pi(), real(1)]]),
        CurveResultantParameter::First,
        &alpha,
        &real(0),
        &real(1),
        policy,
    );
    assert_eq!(
        real_coefficient.status,
        AlgebraicFiberRootCountStatus::Counted
    );
    assert_eq!(real_coefficient.distinct_root_count, Some(0));

    let mut nonunit = alpha;
    nonunit.interval.distinct_root_count = 2;
    let invalid = count_bivariate_fiber_roots_at_algebraic_parameter(
        &relation,
        CurveResultantParameter::First,
        &nonunit,
        &real(0),
        &real(1),
        policy,
    );
    assert_eq!(
        invalid.status,
        AlgebraicFiberRootCountStatus::InvalidEvidence
    );
}

/// Refine a radical coefficient to distinguish two nearby simple roots from a repeated root and
/// check the isolators against the known points.
#[test]
fn selected_fiber_refines_nonrational_coefficients_before_subdividing_clusters() {
    let square = Real::one() + real(2).sqrt().unwrap();
    let alpha = square.clone().sqrt().unwrap();
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        for delta in [rational(1, 1024), Real::zero()] {
            let root = represented_root(
                vec![-square.clone(), Real::zero(), Real::one()],
                Real::one(),
                real(2),
                policy,
            );
            // (y-alpha)^2-delta^2 has two nearby simple roots, or one
            // repeated root. Narrowing y alone cannot sharpen the
            // independent coefficient enclosure alpha in (1,2).
            let polynomial = BivariatePolynomial::new(vec![
                vec![-(&delta * &delta), Real::zero(), Real::one()],
                vec![Real::zero(), real(-2)],
                vec![Real::one()],
            ]);
            let report = isolate_bivariate_fiber_roots_at_algebraic_parameter(
                &polynomial,
                CurveResultantParameter::First,
                &root,
                &Real::one(),
                &real(2),
                AlgebraicFiberRootIsolationConfig::default(),
                policy,
            );
            assert_eq!(report.status, AlgebraicFiberRootIsolationStatus::Isolated);
            assert_ne!(report.certainty, Certainty::Approximate);
            assert!(report.retained_refinement_steps > 0);
            let expected = if delta.definitely_zero() {
                assert!(report.sturm_sequence_length > 0);
                vec![alpha.clone()]
            } else {
                assert_eq!(report.sturm_sequence_length, 0);
                vec![&alpha - &delta, &alpha + &delta]
            };
            assert_eq!(report.intervals.len(), expected.len());
            for (interval, value) in report.intervals.iter().zip(expected) {
                assert_eq!(interval.distinct_root_count, 1);
                assert_eq!(
                    compare_reals(&interval.lower, &value, PredicatePolicy::STRICT).value(),
                    Some(Ordering::Less)
                );
                assert!(matches!(
                    compare_reals(&value, &interval.upper, PredicatePolicy::STRICT).value(),
                    Some(Ordering::Less | Ordering::Equal)
                ));
            }
            assert_eq!(root.interval.lower, Real::one());
            assert_eq!(root.interval.upper, real(2));
        }
    }
}

/// Isolate a fiber over √π with exact real coefficients and check the Bernstein path and its
/// distinct-root report.
#[test]
fn selected_fiber_accepts_exact_real_base_coefficients() {
    // Retain alpha=sqrt(pi) without flattening it into a primitive
    // approximation. Both the defining modulus and an independent fiber
    // coefficient live over exact `Real`; y-alpha still has one selected
    // root in (1,2).
    let relation = BivariatePolynomial::new(vec![vec![Real::zero(), Real::one()], vec![real(-1)]]);
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        let alpha = represented_root(
            vec![-Real::pi(), Real::zero(), Real::one()],
            Real::one(),
            real(2),
            policy,
        );
        let projection = project_bivariate_fiber_at_algebraic_parameter(
            &relation,
            CurveResultantParameter::First,
            &alpha,
            8,
        );
        assert_eq!(
            projection.status,
            AlgebraicFiberProjectionStatus::Constructed
        );
        assert_eq!(projection.coefficients.len(), 3);
        assert_eq!(projection.coefficients[1], Real::zero());
        assert_eq!(
            projection.coefficients[0].clone() + Real::pi() * projection.coefficients[2].clone(),
            Real::zero()
        );

        let report = isolate_bivariate_fiber_roots_at_algebraic_parameter(
            &relation,
            CurveResultantParameter::First,
            &alpha,
            &Real::one(),
            &real(2),
            AlgebraicFiberRootIsolationConfig::default(),
            policy,
        );
        assert_eq!(report.status, AlgebraicFiberRootIsolationStatus::Isolated);
        assert_eq!(report.intervals.len(), 1);
        assert_eq!(report.sturm_sequence_length, 0);
        assert!(report.retained_refinement_steps > 0);
    }
}
