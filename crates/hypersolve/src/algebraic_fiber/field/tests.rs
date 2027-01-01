//! Exercise owned field arithmetic, parameter transport and proof reuse across batches.

use super::*;
use crate::algebraic::algebraic_root_payload_replays_strictly;
use crate::algebraic_fiber::tests::{rational, real, represented_exact_root, represented_root};
use crate::{
    AlgebraicFiberProjectionStatus, BivariatePolynomial, CurveResultantParameter,
    project_bivariate_fiber_at_algebraic_parameter,
};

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

/// A stale unit count can describe two roots or none. The first two
/// intervals used to authorize identity and affine substitution respectively.
/// A failed import must not supply evidence for a later call.
#[test]
fn foreign_selections_require_one_owned_root_before_transport() {
    let base = represented_root(
        vec![real(-2), real(0), real(1)],
        real(1),
        real(2),
        PredicatePolicy::STRICT,
    );
    let fiber = BivariatePolynomial::new(vec![vec![real(0), real(1)], vec![real(-1)]]);
    for (square, lower, upper) in [(2, -2, 2), (8, -3, 3), (2, 0, 1), (8, 3, 4)] {
        let target = represented_root(
            vec![real(-square), real(0), real(1)],
            real(lower),
            real(upper),
            PredicatePolicy::STRICT,
        );
        assert_eq!(
            AlgebraicField::new(&target).unwrap_err(),
            AlgebraicFieldError::InvalidEvidence
        );
        for axis in [
            CurveResultantParameter::First,
            CurveResultantParameter::Second,
        ] {
            let projection =
                project_bivariate_fiber_at_algebraic_parameter(&fiber, axis, &target, 2);
            assert_eq!(
                projection.status,
                AlgebraicFiberProjectionStatus::InvalidEvidence
            );
            assert!(projection.coefficients.is_empty());
        }
        let mut field = AlgebraicField::new(&base).unwrap();
        for _ in 0..2 {
            assert_eq!(
                field.rational_function(&target, vec![real(0), real(1)], vec![real(1)]),
                Err(AlgebraicFieldError::InvalidEvidence),
                "{square} in ({lower}, {upper}]"
            );
            assert!(field.transports.borrow().is_empty());
        }
    }
}

/// A sign change alone cannot distinguish one root from three. The same
/// cubic selects 2 in (1, 2] and (3/2, 5/2]. Changing only the second
/// interval to (0, 4] invalidates its selection even with a warm cache.
#[test]
fn a_changed_isolator_cannot_reuse_an_identity_proof() {
    let base = represented_root(
        vec![real(-6), real(11), real(-6), real(1)],
        real(1),
        real(2),
        PredicatePolicy::STRICT,
    );
    let mut field = AlgebraicField::new(&base).unwrap();
    let mut other = base.clone();
    other.interval.lower = rational(3, 2);
    other.interval.upper = rational(5, 2);
    let import = |field: &mut AlgebraicField, target| {
        field.rational_function(target, vec![real(0), real(1)], vec![real(1)])
    };
    let accepted = import(&mut field, &other).unwrap();
    let residual = field
        .subtract(&accepted, &field.constant(real(2)).unwrap())
        .unwrap();
    assert_eq!(field.sign(&residual), Ok(Ordering::Equal));
    assert_eq!(field.transports.borrow().len(), 1);
    let mut invalid = other.clone();
    invalid.interval.lower = real(0);
    invalid.interval.upper = real(4);
    assert_eq!(
        import(&mut field, &invalid),
        Err(AlgebraicFieldError::InvalidEvidence)
    );
    assert_eq!(field.transports.borrow().len(), 1);
    assert_eq!(import(&mut field, &other), Ok(accepted));
}

/// The excluded lower endpoint cannot be imported as an interval root.
/// A point at the owned upper endpoint is valid even at multiplicity two.
#[test]
fn foreign_endpoint_ownership_precedes_even_constant_quotients() {
    let polynomial = vec![real(1), real(-2), real(1)];
    let source = represented_root(
        polynomial.clone(),
        real(0),
        real(2),
        PredicatePolicy::STRICT,
    );
    let mut field = AlgebraicField::new(&source).unwrap();
    let excluded = represented_root(
        polynomial.clone(),
        real(1),
        real(2),
        PredicatePolicy::STRICT,
    );
    for denominator in [real(0), real(1)] {
        assert_eq!(
            field.rational_function(&excluded, vec![real(0)], vec![denominator]),
            Err(AlgebraicFieldError::InvalidEvidence)
        );
    }
    assert!(field.transports.borrow().is_empty());
    let upper = represented_root(polynomial, real(0), real(1), PredicatePolicy::STRICT);
    let y = field
        .rational_function(&upper, vec![real(-1), real(1)], vec![real(1)])
        .unwrap();
    assert_eq!(field.sign(&y), Ok(Ordering::Equal));
    assert_eq!(
        field.rational_function(&upper, vec![real(0)], vec![real(-1), real(1)]),
        Err(AlgebraicFieldError::DivisionByZero)
    );
}

/// No cold proof or saved substitution can override cancellation. The
/// same batch can retry the affine map after the denied scope ends.
#[test]
fn cancellation_before_and_after_affine_import_keeps_the_cache_reusable() {
    use crate::work_budget::{CancellationToken, WorkBudget, WorkKind, with_cancellable_budget};
    let base = represented_root(
        vec![real(-2), real(0), real(1)],
        real(1),
        real(2),
        PredicatePolicy::STRICT,
    );
    let target = represented_root(
        vec![real(-8), real(0), real(1)],
        real(2),
        real(3),
        PredicatePolicy::STRICT,
    );
    let mut field = AlgebraicField::new(&base).unwrap();
    let import = |field: &mut AlgebraicField| {
        field.rational_function(&target, vec![real(0), real(1)], vec![real(1)])
    };
    for existing in [0, 1] {
        let token = CancellationToken::new();
        let outcome = with_cancellable_budget(WorkBudget::UNLIMITED, &token, || {
            token.cancel();
            assert_eq!(
                import(&mut field),
                Err(AlgebraicFieldError::BudgetExhausted)
            );
        });
        assert_eq!(outcome.result.unwrap_err().kind(), WorkKind::Cancellation);
        assert_eq!(field.transports.borrow().len(), existing);
        let value = import(&mut field).unwrap();
        assert_eq!(value.coefficients(), (&[real(0), real(2)][..], None));
        assert_eq!(field.transports.borrow().len(), 1);
    }
}

/// Import through an immutable value first. Its admitted certificate
/// remains the cache key even after the originating field is gone.
#[test]
fn an_owned_operand_shares_its_admission_with_later_raw_imports() {
    let base = represented_root(
        vec![real(-2), real(0), real(1)],
        real(1),
        real(2),
        PredicatePolicy::STRICT,
    );
    let target = represented_root(
        vec![real(-8), real(0), real(1)],
        real(2),
        real(3),
        PredicatePolicy::STRICT,
    );
    let mut other = AlgebraicField::new(&target).unwrap();
    let y = other
        .rational_function(&target, vec![real(0), real(1)], vec![real(1)])
        .unwrap();
    let y = other.finish(y).unwrap();
    let mut field = AlgebraicField::new(&base).unwrap();
    let twice = field.add(&y, &field.constant(real(0)).unwrap()).unwrap();
    assert!(Arc::ptr_eq(&field.transports.borrow()[0].source, &y.source));
    drop(y);
    assert_eq!(
        field.rational_function(&target, vec![real(0), real(1)], vec![real(1)]),
        Ok(twice)
    );
    assert_eq!(field.transports.borrow().len(), 1);
}
