//! Refuse residue rows and shared owners separately, then retry from certified inputs.

use super::*;
use hypersolve::{AlgebraicField as Field, AlgebraicFieldError::StorageUnavailable};
use std::cmp::Ordering;

/// The original presentation and mutable working modulus have distinct
/// owners. Reopening a saved value also needs an independent modulus.
#[test]
fn retained_certificates() {
    let root = sqrt2();
    for skip in 0..2 {
        assert_eq!(
            refuse_matching_row::<Real, _>(3, skip, || Field::new(&root)).err(),
            Some(StorageUnavailable)
        );
    }
    let field = Field::new(&root).unwrap();
    assert_eq!(
        refuse_row::<Real, _>(1, || field.constant(Real::one())),
        Err(StorageUnavailable)
    );
    let saved = field.constant(Real::one()).unwrap();
    let saved = field.finish(saved).unwrap();
    assert_eq!(
        refuse_row::<Real, _>(3, || Field::from_value(&saved)).err(),
        Some(StorageUnavailable)
    );
    let mut field = Field::from_value(&saved).unwrap();
    assert_eq!(field.selected_root(), &root);
    assert_eq!(field.sign(&saved), Ok(Ordering::Greater));
    assert_eq!(saved.coefficients(), (ints(&[1]).as_slice(), None));
}

/// At x = √2, check cancellation, x³ = 2x and the zeroth power.
/// A borrowed operand must remain valid after each failed construction.
#[test]
fn residue_arithmetic() {
    let root = sqrt2();
    let mut field = Field::new(&root).unwrap();
    let x = field
        .rational_function(&root, ints(&[0, 1]), ints(&[1]))
        .unwrap();
    for operation in [Field::add, Field::subtract] {
        assert_eq!(
            refuse_row::<Real, _>(2, || operation(&field, &x, &x)),
            Err(StorageUnavailable)
        );
    }
    for (power, len) in [(0, 1), (3, 2)] {
        assert_eq!(
            refuse_row::<Real, _>(len, || field.pow(&x, power)),
            Err(StorageUnavailable)
        );
    }
    let twice = field.add(&x, &x).unwrap();
    assert_eq!(twice.coefficients(), (ints(&[0, 2]).as_slice(), None));
    let zero = field.subtract(&x, &x).unwrap();
    assert_eq!(zero.coefficients(), (ints(&[0]).as_slice(), None));
    assert_eq!(field.pow(&x, 3).unwrap(), twice);
    assert_eq!(
        field.pow(&x, 0).unwrap(),
        field.constant(Real::one()).unwrap()
    );
    assert_eq!(x.coefficients(), (ints(&[0, 1]).as_slice(), None));
    #[cfg(feature = "dispatch-trace")]
    {
        check_quotient_dispatch(|| field.add(&x, &x).unwrap(), 0, 3, 0);
        check_quotient_dispatch(|| field.subtract(&x, &x).unwrap(), 0, 4, 0);
        check_quotient_dispatch(|| field.pow(&x, 3).unwrap(), 1, 8, 1);
        check_quotient_dispatch(|| field.pow(&x, 0).unwrap(), 0, 0, 1);
    }
}

/// Warm only the relation √8 = 2√2. Refuse the first Horner row
/// for 1 + √8 or the zero row for an empty foreign numerator.
#[test]
fn cached_affine_transport() {
    let source = sqrt2();
    let target = support::root(&[-8, 0, 1], Real::from(2), Real::from(3));
    let mut field = Field::new(&source).unwrap();
    let x = field
        .rational_function(&target, ints(&[0, 1]), ints(&[1]))
        .unwrap();
    assert_eq!(x.coefficients(), (ints(&[0, 2]).as_slice(), None));
    for (input, expected) in [(&[1_i64, 1][..], &[1_i64, 2][..]), (&[], &[0])] {
        let numerator = ints(input);
        let denominator = ints(&[1]);
        let failed = refuse_row::<Real, _>(1, || {
            field.rational_function(&target, numerator, denominator)
        });
        assert_eq!(failed, Err(StorageUnavailable));
        let result = field
            .rational_function(&target, ints(input), ints(&[1]))
            .unwrap();
        assert_eq!(result.coefficients(), (ints(expected).as_slice(), None));
    }
}

/// A refused sign key or table cannot publish the sign. Deny both in
/// sequence, then prove positivity and check that reuse needs no arithmetic.
#[test]
fn sign_cache() {
    let root = sqrt2();
    let mut field = Field::new(&root).unwrap();
    let x = field
        .rational_function(&root, ints(&[0, 1]), ints(&[1]))
        .unwrap();
    let mut slots = Vec::<(Vec<Real>, Ordering)>::new();
    slots.try_reserve(1).unwrap();
    for _ in 0..2 {
        assert_eq!(
            refuse_row::<Real, _>(2, || field.sign(&x)),
            Err(StorageUnavailable)
        );
        assert_eq!(
            refuse_row::<(Vec<Real>, Ordering), _>(slots.capacity(), || field.sign(&x)),
            Err(StorageUnavailable)
        );
    }
    assert_eq!(field.sign(&x), Ok(Ordering::Greater));
    #[cfg(feature = "dispatch-trace")]
    check_quotient_dispatch(|| field.sign(&x).unwrap(), 0, 0, 0);
}

/// Division by x removes the unselected factor x from x(x²−2).
/// The old representative x² must reduce to 2 under the shorter
/// modulus both when signing and when finishing the batch.
#[test]
fn older_residue() {
    let root = support::root(&[0, -2, 0, 1], Real::one(), Real::from(2));
    for deny_finish in [false, true] {
        let mut field = Field::new(&root).unwrap();
        let square = field
            .rational_function(&root, ints(&[0, 0, 1]), ints(&[1]))
            .unwrap();
        let x = field
            .rational_function(&root, ints(&[0, 1]), ints(&[1]))
            .unwrap();
        assert_eq!(
            field.divide(&x, &x).unwrap().exact_value(),
            Some(&Real::one())
        );
        assert_eq!(
            field.selected_root().polynomial_coefficients,
            ints(&[-2, 0, 1])
        );
        assert_eq!(
            refuse_row::<Real, _>(3, || field.sign(&square)),
            Err(StorageUnavailable)
        );
        assert_eq!(field.sign(&square), Ok(Ordering::Greater));
        if deny_finish {
            assert_eq!(
                refuse_row::<Real, _>(3, || field.finish(square.clone())),
                Err(StorageUnavailable)
            );
            assert_eq!(square.coefficients(), (ints(&[0, 0, 1]).as_slice(), None));
            assert_eq!(
                Field::from_value(&square).unwrap().sign(&square),
                Ok(Ordering::Greater)
            );
        } else {
            let result = field.finish(square).unwrap();
            assert_eq!(result.coefficients(), (ints(&[2]).as_slice(), None));
            assert_eq!(
                result.selected_root().polynomial_coefficients,
                ints(&[-2, 0, 1])
            );
        }
    }
}

/// In the fiber u² = 2, both 1/1 and 0/(1+u) have constant
/// reductions. Reject each of the last eight singleton rows, including
/// zero padding and unit export. No partial numerator may escape.
#[test]
fn fiber_padding_and_export() {
    use hypersolve::{
        AlgebraicFiberRationalReductionStatus as Status, BivariatePolynomial,
        CurveResultantParameter,
        reduce_bivariate_rational_function_at_algebraic_parameter as reduce,
    };
    let root = sqrt2();
    let p = |c: &[i64]| BivariatePolynomial::new(vec![ints(c)]);
    let fiber = p(&[-2, 0, 1]);
    for (numerator, denominator, value) in [(p(&[1]), p(&[1]), 1), (p(&[0]), p(&[1, 1]), 0)] {
        for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
            let query = || {
                reduce(
                    &fiber,
                    &numerator,
                    &denominator,
                    CurveResultantParameter::First,
                    &root,
                    policy,
                )
            };
            for later in 0..8 {
                let stopped = refuse_row_from_end::<Real, _>(1, later, query);
                assert_eq!(stopped.status, Status::StorageUnavailable);
                assert!(stopped.numerator_coefficients.is_empty());
                assert!(stopped.denominator_coefficients.is_empty());
            }
            let retry = query();
            assert_eq!(retry.status, Status::ReducedToRetainedField);
            assert_eq!(retry.numerator_coefficients, ints(&[value]));
            assert_eq!(retry.denominator_coefficients, ints(&[1]));
            assert_eq!(retry.certainty, hyperlimit::Certainty::Exact);
            #[cfg(feature = "dispatch-trace")]
            check_quotient_dispatch(query, 0, if value == 1 { 4 } else { 11 }, 3);
        }
    }
}

/// Match the allocation layout of a triomphe owner, without relying on
/// a particular pointer width. No instance or reference count is created.
#[repr(C)]
struct Owner<T> {
    /// The single strong count precedes the aligned payload.
    count: std::sync::atomic::AtomicUsize,
    /// The field stores the certificate or both coefficient buffers here.
    payload: T,
}

/// The original, transported and refined presentations use the same layout.
type RootOwner = Owner<hypersolve::AlgebraicRootRepresentation>;

/// A residue stores a numerator and an optional explicit denominator.
type ResidueOwner = Owner<(Vec<Real>, Option<Vec<Real>>)>;

/// Withhold the original presentation and the foreign transport key.
/// Two denials on the same batch must each reach the owner allocation.
/// A cached substitution would incorrectly skip the second refusal.
#[test]
fn shared_certificates() {
    let root = sqrt2();
    assert_eq!(
        refuse_row::<RootOwner, _>(1, || Field::new(&root)).err(),
        Some(StorageUnavailable)
    );
    let mut field = Field::new(&root).unwrap();
    let foreign = support::root(&[-8, 0, 1], Real::from(2), Real::from(3));
    let mut transport = || field.rational_function(&foreign, ints(&[0, 1]), ints(&[1]));
    for _ in 0..2 {
        assert_eq!(
            refuse_row::<RootOwner, _>(1, &mut transport),
            Err(StorageUnavailable)
        );
    }
    #[cfg(feature = "dispatch-trace")]
    check_quotient_dispatch(&mut transport, 4, 23, 12);
    let twice = transport().unwrap();
    assert_eq!(twice.coefficients(), (ints(&[0, 2]).as_slice(), None));
    assert_eq!(field.sign(&twice), Ok(Ordering::Greater));
}

/// Refuse the immutable result after the rows are ready. Fresh batches
/// keep earlier scratch and cache insertions identical on the counting
/// and failing runs, including division by the selected generator.
#[test]
fn shared_results() {
    let root = sqrt2();
    let mut field = Field::new(&root).unwrap();
    let x = field
        .rational_function(&root, ints(&[0, 1]), ints(&[1]))
        .unwrap();
    use hypersolve::{AlgebraicFieldError, AlgebraicFieldValue};
    let check =
        |operation: &dyn Fn(&mut Field) -> Result<AlgebraicFieldValue, AlgebraicFieldError>,
         expected: &[i64]| {
            let query = || operation(&mut Field::from_value(&x)?);
            assert_eq!(
                refuse_final_row::<ResidueOwner, _>(1, query),
                Err(StorageUnavailable)
            );
            assert_eq!(
                query().unwrap().coefficients(),
                (ints(expected).as_slice(), None)
            );
        };
    check(&|f| f.constant(Real::one()), &[1]);
    check(
        &|f| f.rational_function(&root, ints(&[0, 1]), ints(&[1])),
        &[0, 1],
    );
    check(&|f| f.add(&x, &x), &[0, 2]);
    check(&|f| f.subtract(&x, &x), &[0]);
    check(&|f| f.multiply(&x, &x), &[2]);
    check(&|f| f.divide(&x, &x), &[1]);
    check(&|f| f.pow(&x, 3), &[0, 2]);
    assert_eq!(field.sign(&x), Ok(Ordering::Greater));
}

/// Finalization in a different field must retain the transported element.
/// Keep the original generator usable if publication of 2√2 fails.
#[test]
fn transported_owner() {
    let root = sqrt2();
    let foreign = support::root(&[-8, 0, 1], Real::from(2), Real::from(3));
    let mut other = Field::new(&foreign).unwrap();
    let y = other
        .rational_function(&foreign, ints(&[0, 1]), ints(&[1]))
        .unwrap();
    let query = || Field::new(&root)?.finish(y.clone());
    assert_eq!(
        refuse_final_row::<ResidueOwner, _>(1, query),
        Err(StorageUnavailable)
    );
    assert_eq!(y.selected_root(), &foreign);
    assert_eq!(y.coefficients(), (ints(&[0, 1]).as_slice(), None));
    let result = query().unwrap();
    assert_eq!(result.selected_root(), &root);
    assert_eq!(result.coefficients(), (ints(&[0, 2]).as_slice(), None));
}

/// Removing the unselected factor x makes the saved x² reduce to 2.
/// The new residue and shorter root have independent owners. Withhold
/// either, including after reduction succeeds, then retry from x².
#[test]
fn shortened_owners() {
    let root = support::root(&[0, -2, 0, 1], Real::one(), Real::from(2));
    let mut field = Field::new(&root).unwrap();
    let square = field
        .rational_function(&root, ints(&[0, 0, 1]), ints(&[1]))
        .unwrap();
    let x = field
        .rational_function(&root, ints(&[0, 1]), ints(&[1]))
        .unwrap();
    let prepare = || {
        let mut batch = Field::from_value(&square).unwrap();
        let unit = batch.divide(&x, &x).unwrap();
        assert_eq!(unit.exact_value(), Some(&Real::one()));
        batch
    };
    let batch = prepare();
    assert_eq!(
        refuse_row::<ResidueOwner, _>(1, || batch.finish(square.clone())),
        Err(StorageUnavailable)
    );
    for value in [&x, &square] {
        let batch = prepare();
        assert_eq!(
            refuse_row::<RootOwner, _>(1, || batch.finish(value.clone())),
            Err(StorageUnavailable)
        );
    }
    assert_eq!(square.selected_root(), &root);
    let result = prepare().finish(square).unwrap();
    assert_eq!(
        result.selected_root().polynomial_coefficients,
        ints(&[-2, 0, 1])
    );
    assert_eq!(result.coefficients(), (ints(&[2]).as_slice(), None));
}
